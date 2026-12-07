from pathlib import Path
from threading import RLock

from .atomic import atomic_write_json, read_json


def state_directory(root, simulate=False):
    return Path(root) / (".simulation" if simulate else ".state")


class AxisPoseStore:
    def __init__(self, root, *, simulate=False):
        self.path = state_directory(root, simulate) / "axis_pose.json"
        self._lock = RLock()

    def read_snapshot(self):
        return read_json(self.path, {})

    def merge(self, **channels):
        with self._lock:
            snapshot = self.read_snapshot()
            for name, values in channels.items():
                snapshot.setdefault(name, {}).update(values)
            atomic_write_json(self.path, snapshot)
            return snapshot

    def clear(self):
        self.path.unlink(missing_ok=True)


class TaughtPointStore:
    def __init__(self, root, *, simulate=False):
        self.path = state_directory(root, simulate) / "taught_points.json"

    def read_snapshot(self):
        return read_json(self.path, {})

    def save(self, name, coords):
        points = self.read_snapshot()
        points[name] = coords
        atomic_write_json(self.path, points)
