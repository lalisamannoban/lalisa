"""Strict validation of the JSON shapes and their source locations."""
import math
import re

from ..domain.commands import CommandType
from ..domain.errors import SchemaError
from ..protocol import codes, frames, rpc
from ..protocol.validation import validate_request

_NAME = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_-]{0,79}\Z")
_VAR = re.compile(r"\$\{([A-Za-z_][A-Za-z0-9_]*)\}\Z")


class Location:
    def __init__(self, file, field="$"):
        self.file = str(file)
        self.field = field

    def at(self, key):
        tail = f"[{key}]" if type(key) is int else f".{key}"
        return Location(self.file, self.field + tail)

    def fail(self, message):
        raise SchemaError(f"{self.file} {self.field}：{message}", file=self.file, field=self.field)


def shape(value, location, required=(), optional=()):
    if not isinstance(value, dict):
        location.fail("必须为对象")
    for key in sorted(set(required) - value.keys()):
        location.at(key).fail("缺少字段")
    for key in sorted(value.keys() - set(required) - set(optional)):
        location.at(key).fail("未知字段")


def name(value, location):
    if not isinstance(value, str) or _NAME.fullmatch(value) is None:
        location.fail("必须为字母、数字、下划线或连字符组成的名称")
    return value


def title(value, location):
    if not isinstance(value, str) or not value.strip():
        location.fail("必须为非空字符串")
    return value


def number(value, location, low, high):
    if type(value) not in (int, float) or not low <= value <= high or not math.isfinite(value):
        location.fail(f"必须为 {low}..{high} 的有限数值")
    return value


def variable(value):
    match = _VAR.fullmatch(value) if isinstance(value, str) else None
    return match.group(1) if match else None


def parameters(value, location):
    if not isinstance(value, dict):
        location.fail("必须为参数对象")
    for key, item in value.items():
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key):
            location.at(key).fail("参数名无效")
        if type(item) not in (str, int, float, bool) or (
                type(item) is float and not math.isfinite(item)):
            location.at(key).fail("参数值必须为有限数值、字符串或布尔值")
    return value


def validate_points(value, location):
    if not isinstance(value, dict):
        location.fail("必须为点位对象")
    for key, point in value.items():
        here = location.at(key)
        name(key, here)
        shape(point, here, optional=codes.AXES)
        if not point:
            here.fail("点位至少需要一个轴坐标")
        for axis, coord in point.items():
            number(coord, here.at(axis), 0, 2147483.647)
    return value


def validate_manifest(value, location):
    shape(value, location, ("protocols",))
    protocols = value["protocols"]
    here = location.at("protocols")
    if not isinstance(protocols, list):
        here.fail("必须为流程数组")
    ids = set()
    for i, entry in enumerate(protocols):
        row = here.at(i)
        shape(entry, row, ("id", "title", "workflow"), ("description",))
        key = name(entry["id"], row.at("id"))
        if key in ids:
            row.at("id").fail("流程 ID 重复")
        ids.add(key)
        name(entry["workflow"], row.at("workflow"))
        title(entry["title"], row.at("title"))
        if "description" in entry:
            title(entry["description"], row.at("description"))
    return protocols


def validate_definition(value, location):
    shape(value, location, ("steps",), ("title", "params"))
    if "title" in value:
        title(value["title"], location.at("title"))
    parameters(value.get("params", {}), location.at("params"))
    validate_steps(value["steps"], location.at("steps"))
    return value


def validate_steps(steps, location, depth=0):
    if depth > 32:
        location.fail("步骤嵌套超过 32 层")
    if not isinstance(steps, list) or not steps:
        location.fail("必须为非空步骤数组")
    ids = set()
    for i, step in enumerate(steps):
        here = location.at(i)
        if not isinstance(step, dict):
            here.fail("步骤必须为对象")
        key = name(step.get("id", str(i + 1)), here.at("id"))
        if key in ids:
            here.at("id").fail("同级步骤 ID 重复")
        ids.add(key)
        if "title" in step:
            title(step["title"], here.at("title"))
        kind = step.get("type")
        if "ref" in step:
            shape(step, here, ("ref",), ("id", "title", "params"))
            name(step["ref"], here.at("ref"))
            parameters(step.get("params", {}), here.at("params"))
        elif kind == "parallel":
            shape(step, here, ("type", "actions"), ("id", "title"))
            actions = step["actions"]
            if not isinstance(actions, list) or not 2 <= len(actions) <= 4:
                here.at("actions").fail("并行组必须有 2..4 个动作")
            channels = set()
            for j, item in enumerate(actions):
                branch = here.at("actions").at(j)
                channel = validate_action(item, branch, resolve=False)[1]
                if channel is None:
                    continue
                if channel >= codes.MOTION_CHANNELS:
                    branch.at("type").fail("并行组只允许运动通道动作")
                if channel in channels:
                    branch.fail(f"并行通道 {channel.name} 重复")
                channels.add(channel)
        elif kind == "wait":
            shape(step, here, ("type", "seconds"), ("id", "title"))
            if not variable(step["seconds"]):
                number(step["seconds"], here.at("seconds"), 0, 3600)
        elif kind == "loop":
            shape(step, here, ("type", "count", "steps"), ("id", "title", "var"))
            if not variable(step["count"]):
                count(step["count"], here.at("count"))
            if "var" in step and (not isinstance(step["var"], str)
                                  or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", step["var"])):
                here.at("var").fail("循环变量名无效")
            validate_steps(step["steps"], here.at("steps"), depth + 1)
        else:
            validate_action(step, here, resolve=False)


def count(value, location):
    if type(value) is not int or not 1 <= value <= 1000:
        location.fail("循环次数必须为 1..1000 的整数")
    return value


def validate_action(item, location, *, resolve=True):
    if not isinstance(item, dict):
        location.fail("动作必须为对象")
    try:
        kind = CommandType(item.get("type"))
    except (ValueError, TypeError):
        location.at("type").fail("未知或缺少动作类型")
    axis_required = not kind.name.startswith(("GRIP_", "LED_"))
    axis = item.get("axis")
    if axis_required and not resolve and variable(axis):
        axis = "x"
        channel_known = False
    else:
        channel_known = True
    if axis_required and axis not in codes.AXES:
        location.at("axis").fail("必须为 x、y 或 z")
    command = frames.command_for(kind, axis)
    names = frames.request_fields(command)
    required = ["type"] + (["axis"] if axis_required else [])
    required += [key for key in names if key not in frames.OPTIONAL_REQUEST_FIELDS]
    shape(item, location, required, ("id", "title", *names))
    if "id" in item:
        name(item["id"], location.at("id"))
    if "title" in item:
        title(item["title"], location.at("title"))
    values = {key: item[key] for key in names if key in item}
    unresolved = not resolve and (not channel_known or any(
        variable(v) or (key == "target_mm" and isinstance(v, str) and v.startswith("point."))
        for key, v in values.items()))
    if unresolved:
        return kind, codes.channel_of(command) if channel_known else None, None
    try:
        if command == codes.Command.LED_SET:
            for key in ("r", "g", "b"):
                if type(values[key]) is not int or not 0 <= values[key] <= 255:
                    location.at(key).fail("颜色分量必须为 0..255 的整数")
                values[key] = min(values[key], codes.LED_MAX_COMPONENT)
        payload = frames.encode_request(command, **values)
    except ValueError as exc:
        key = str(exc).split("：", 1)[0]
        (location.at(key) if key in names else location).fail(str(exc))
    result, key = validate_request(payload)
    if result != rpc.Result.OK:
        location.at(key).fail(rpc.RESULTS[result])
    return kind, codes.channel_of(command), payload
