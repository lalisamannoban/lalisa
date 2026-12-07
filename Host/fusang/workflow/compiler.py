import hashlib
import json

from ..domain.commands import ActionStep, CompiledPlan, ParallelStep, WaitStep
from ..protocol.codes import AXES, MOTION_CHANNELS
from . import schema


def compile_action(data, location, *, step_id=None, title=None):
    kind, channel, frame = schema.validate_action(data, location)
    step_id = step_id or data.get("id") or kind.value
    return ActionStep(step_id, title or data.get("title") or step_id, kind, channel, frame)


def describe_step(step):
    result = {"id": step.id, "title": step.title}
    if isinstance(step, ActionStep):
        return {**result, "type": step.type.value, "channel": step.channel,
                "frame": step.frame.hex(" ").upper()}
    if isinstance(step, ParallelStep):
        return {**result, "type": "parallel", "actions": [describe_step(a) for a in step.actions]}
    return {**result, "type": "wait", "seconds": step.seconds}


def _resolve(value, params, location):
    key = schema.variable(value)
    if key is None:
        return value
    if key not in params:
        location.fail(f"参数 {key} 未定义")
    return params[key]


class WorkflowCompiler:
    def __init__(self, repository, points=None):
        self.repository = repository
        self.points = repository.points() if points is None else points

    def compile(self, entry, params=None):
        data, location = self.repository.definition("workflows", entry["workflow"])
        supplied = schema.parameters(params if params is not None else {}, location.at("params"))
        effective = dict(data.get("params", {}))
        for key, value in supplied.items():
            if key not in effective:
                location.at("params").at(key).fail("未知流程参数")
            effective[key] = value
        steps = list(self._expand(data["steps"], location.at("steps"), effective))
        if len(steps) > 10000:
            location.fail("展开后步骤超过 10000")
        title = data.get("title", entry["title"])
        preview = [describe_step(step) for step in steps]
        digest = hashlib.sha256(json.dumps(preview, ensure_ascii=False, sort_keys=True,
                                          allow_nan=False).encode()).hexdigest()
        return CompiledPlan(entry["id"], title, tuple(steps), digest)

    def _expand(self, steps, location, params, *, prefix="", references=(), depth=0, budget=None):
        if depth > 32:
            location.fail("步骤和模块引用嵌套超过 32 层")
        if budget is None:
            budget = [10000]
        for index, source in enumerate(steps):
            here = location.at(index)
            budget[0] -= 1
            if budget[0] < 0:
                here.fail("步骤及引用展开超过 10000")
            step_id = prefix + source.get("id", str(index + 1))
            title = source.get("title", step_id)
            kind = source.get("type")
            nested = dict(prefix=step_id + "/", references=references, depth=depth + 1, budget=budget)
            if "ref" in source:
                ref = source["ref"]
                if ref in references:
                    here.at("ref").fail("循环引用 " + " → ".join((*references, ref)))
                data, child = self.repository.definition("modules", ref, referenced_at=here.at("ref"))
                child_params = {**params, **data.get("params", {})}
                for name, value in source.get("params", {}).items():
                    child_params[name] = _resolve(value, params, here.at("params").at(name))
                nested["references"] = (*references, ref)
                yield from self._expand(data["steps"], child.at("steps"), child_params, **nested)
            elif kind == "loop":
                count_at = here.at("count")
                count = schema.count(_resolve(source["count"], params, count_at), count_at)
                for repeat in range(1, count + 1):
                    loop_params = {**params, source.get("var", "index"): repeat}
                    nested["prefix"] = f"{step_id}/{repeat}/"
                    yield from self._expand(source["steps"], here.at("steps"), loop_params, **nested)
            elif kind == "parallel":
                actions = []
                channels, ids = set(), set()
                for i, item in enumerate(source["actions"]):
                    branch = here.at("actions").at(i)
                    branch_id = step_id + "/" + item.get("id", str(i + 1))
                    action = self._action(item, branch, params, branch_id)
                    if action.channel in channels:
                        branch.fail("并行通道重复")
                    if action.channel >= MOTION_CHANNELS:
                        branch.at("type").fail("并行组只允许运动通道动作")
                    if branch_id in ids:
                        branch.at("id").fail("并行动作 ID 重复")
                    channels.add(action.channel)
                    ids.add(branch_id)
                    actions.append(action)
                yield ParallelStep(step_id, title, tuple(actions))
            elif kind == "wait":
                field = here.at("seconds")
                seconds = schema.number(_resolve(source["seconds"], params, field), field, 0, 3600)
                yield WaitStep(step_id, title, seconds)
            else:
                yield self._action(source, here, params, step_id)

    def _action(self, source, location, params, step_id):
        values = {key: _resolve(value, params, location.at(key)) for key, value in source.items()
                  if key not in ("id", "title", "type")}
        target = values.get("target_mm")
        if isinstance(target, str) and target.startswith("point."):
            point_id = target[6:]
            here = location.at("target_mm")
            schema.name(point_id, here)
            axis = values.get("axis")
            if axis not in AXES:
                location.at("axis").fail("必须为 x、y 或 z")
            if point_id not in self.points or axis not in self.points[point_id]:
                here.fail(f"点位 {point_id} 缺少 {axis.upper()} 坐标")
            values["target_mm"] = self.points[point_id][axis]
        return compile_action({**source, **values}, location, step_id=step_id)
