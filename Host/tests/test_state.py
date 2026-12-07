import io
import json
import os
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import patch

from fusang.config.loader import load_config
from fusang.domain.commands import CompiledPlan
from fusang.domain.errors import BusBusyError, ConfigError, FusangError
from fusang.runtime.events import EventLog, JsonLineSink
from fusang.state.atomic import atomic_write_json, read_json
from fusang.state.checkpoint import CheckpointStore
from fusang.state.pose import AxisPoseStore
from fusang.state.runtime_state import DeviceRuntimeState
from fusang.transport.lock import BusLock


class StateTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)

    def test_atomic_replace_and_win32_retry(self):
        path = self.root / "state.json"
        atomic_write_json(path, {"value": "初始"})
        real_replace = os.replace
        tries = []

        def busy_then_replace(source, target):
            tries.append(1)
            if len(tries) < 3:
                exc = PermissionError("sharing violation")
                exc.winerror = 32
                raise exc
            real_replace(source, target)

        with patch("fusang.state.atomic.os.replace", side_effect=busy_then_replace):
            atomic_write_json(path, {"value": "新状态"})
        self.assertEqual(len(tries), 3)
        self.assertEqual(read_json(path), {"value": "新状态"})
        self.assertEqual(list(self.root.iterdir()), [path])
        with self.assertRaises(FusangError):
            atomic_write_json(path, {"value": float("nan")})
        self.assertEqual(read_json(path), {"value": "新状态"})
        self.assertEqual(list(self.root.iterdir()), [path])

    def test_sim_and_hardware_have_separate_state_layers(self):
        plan = CompiledPlan("test", "title", (), "digest")
        for simulate, value in ((False, 1), (True, 2)):
            pose = AxisPoseStore(self.root, simulate=simulate)
            pose.merge(x={"pos_mm": value, "homed": True})
            state = DeviceRuntimeState(self.root, simulate=simulate)
            state.write("paused", next_index=value)
            checkpoint = CheckpointStore(self.root, simulate=simulate)
            checkpoint.save(plan, value, resumable=True)
            self.assertEqual(len({pose.path, state.path, checkpoint.path}), 3)
            self.assertEqual(pose.path.parent.name, ".simulation" if simulate else ".state")
        for simulate, value in ((False, 1), (True, 2)):
            self.assertEqual(AxisPoseStore(self.root, simulate=simulate).read_snapshot()["x"]["pos_mm"], value)
            self.assertEqual(DeviceRuntimeState(self.root, simulate=simulate).read_snapshot()["next_index"], value)
            self.assertEqual(CheckpointStore(self.root, simulate=simulate).read_snapshot()["next_index"], value)

    def test_read_snapshot_is_read_only_and_startup_repairs(self):
        state = DeviceRuntimeState(self.root)
        state.write("running", next_index=4)
        mtime = state.path.stat().st_mtime_ns
        readonly = DeviceRuntimeState(self.root, repair=False)
        with ThreadPoolExecutor() as pool:
            snapshots = list(pool.map(lambda _: readonly.read_snapshot(), range(30)))
        self.assertEqual(state.path.stat().st_mtime_ns, mtime)
        self.assertTrue(all(row["status"] == "running" for row in snapshots))
        snapshot = DeviceRuntimeState(self.root).read_snapshot()
        self.assertEqual((snapshot["status"], snapshot["next_index"]), ("error", 4))
        self.assertIn("异常中断", snapshot["message"])

    def test_pose_store_concurrent_updates(self):
        store = AxisPoseStore(self.root)
        with ThreadPoolExecutor() as pool:
            list(pool.map(lambda axis: store.merge(**{axis: {"homed": True}}), ("x", "y", "z")))
        self.assertEqual(set(store.read_snapshot()), {"x", "y", "z"})

    def test_bus_lock_is_exclusive_and_released_on_close(self):
        path = self.root / "bus"
        with BusLock(path):
            with self.assertRaises(BusBusyError):
                BusLock(path).acquire()
        with BusLock(path):
            self.assertTrue(path.exists())

    def test_device_config_explicit_path_and_env(self):
        defaults = load_config()
        self.assertEqual([defaults.axes[a].max_mm for a in ("x", "y", "z")], [2000, 450, 230])
        self.assertEqual(defaults.can.bitrate, 500000)
        missing = self.root / "absent.json"
        with patch.dict(os.environ, {"FUSANG_DEVICE_CONFIG": str(missing)}):
            with self.assertRaises(ConfigError) as caught:
                load_config()
            self.assertEqual(caught.exception.details["file"], str(missing))
        with self.assertRaises(ConfigError):
            load_config(missing)
        path = self.root / "invalid.json"
        path.write_text('{"axes":{},"grip":{},"can":{}}', encoding="utf-8")
        with self.assertRaises(ConfigError) as caught:
            load_config(path)
        self.assertEqual(caught.exception.details["field"], "$.axes.x")

    def test_json_line_sink_and_ring(self):
        stream = io.StringIO()
        log = EventLog(capacity=2, sink=JsonLineSink(stream))
        for step in ("甲", "乙", "丙"):
            log.emit("step_done", step=step)
        self.assertEqual([row["id"] for row in log.read()], [2, 3])
        self.assertEqual(log.read(2)[0]["step"], "丙")
        self.assertEqual([json.loads(line)["step"] for line in stream.getvalue().splitlines()],
                         ["甲", "乙", "丙"])
