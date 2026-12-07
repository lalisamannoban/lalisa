from .atomic import atomic_write_json, read_json
from .pose import state_directory


class DeviceRuntimeState:
    def __init__(self, root, *, simulate=False, repair=True):
        self.path = state_directory(root, simulate) / "device_runtime_state.json"
        if repair:
            self.restore()

    def restore(self):
        snapshot = self.read_snapshot()
        if snapshot["status"] == "running":
            self.write("error", **{**snapshot, "message": "上次运行异常中断，请检查设备并恢复"})

    def read_snapshot(self):
        return read_json(self.path, {"status": "idle"})

    def write(self, new_status, **values):
        snapshot = {**values, "status": new_status}
        atomic_write_json(self.path, snapshot)
        return snapshot

    def clear(self):
        self.path.unlink(missing_ok=True)
