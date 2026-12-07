from ..domain.errors import PreflightError
from .atomic import atomic_write_json, read_json
from .pose import state_directory


class CheckpointStore:
    def __init__(self, root, *, simulate=False):
        self.path = state_directory(root, simulate) / "flow_checkpoint.json"

    def read_snapshot(self):
        return read_json(self.path)

    def save(self, plan, next_index, *, resumable):
        atomic_write_json(self.path, dict(plan=plan.id, digest=plan.digest,
                                          next_index=next_index, resumable=resumable))

    def resume_index(self, plan):
        row = self.read_snapshot()
        if not row or not row.get("resumable"):
            raise PreflightError("没有可续跑的边界暂停断点")
        if row.get("plan") != plan.id or row.get("digest") != plan.digest:
            raise PreflightError("工艺计划已变化，断点与当前计划不匹配")
        index = row.get("next_index")
        if type(index) is not int or not 0 <= index < len(plan.steps):
            raise PreflightError("断点步骤索引无效")
        return index

    def clear(self):
        self.path.unlink(missing_ok=True)
