import json
import tempfile
import threading
import time
import unittest

from fusang.config.loader import load_config
from fusang.protocol import rpc
from fusang.protocol.codes import Command as C
from fusang.services.controller import Controller
from fusang.ui.panel import serve
from scripts.smoke_panel import PanelClient, run_smoke


class PanelTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.controller = Controller(load_config(), backend="simulate", state_root=folder.name,
                                     simulator_options={"motion_s": .075})
        self.addCleanup(self.controller.close)
        server = serve(self.controller, port=0)
        self.addCleanup(server.server_close)
        self.worker = threading.Thread(target=server.serve_forever, daemon=True)
        self.worker.start()
        self.addCleanup(self._shutdown, server)
        self.client = PanelClient(f"http://127.0.0.1:{server.server_port}")

    def _shutdown(self, server):
        server.shutdown()
        self.worker.join()

    def test_full_operator_flow(self):
        for asset in ("/panel.css", "/panel.js"):
            status, payload = self.client.request(asset)
            self.assertEqual(status, 200)
            self.assertGreater(len(payload), 0)
        run_smoke(self.client)

    def test_http_error_has_schema_location_and_status(self):
        code, payload = self.client.request("/api/action", {"type": "home", "axis": "A"})
        body = json.loads(payload)
        self.assertEqual(code, 400)
        self.assertEqual(body["error"]["field"], "$.axis")
        self.assertEqual(self.client.request("/api/does-not-exist")[0], 404)
        self.assertEqual(self.client.request("/api/does-not-exist", {})[0], 404)

    def test_stop_during_workflow_and_recover(self):
        self.client.call("connect", {})
        self.client.call("workflow/run", {"id": "capping_demo"})
        self.client.wait_for("running")
        stopped = self.client.call("workflow/stop", {})
        self.assertEqual(stopped["state"], 3)
        self.client.wait_for("stopped")
        self.assertEqual(self.client.call("recover", {})["state"], 0)
        snapshot = self.client.call("status")
        self.assertEqual(snapshot["runtime"]["status"], "idle")
        self.assertIsNotNone(snapshot["checkpoint"])
        self.assertFalse(snapshot["checkpoint"]["resumable"])

    def test_status_polling_does_not_write_pose_or_runtime(self):
        self.client.call("connect", {})
        self.client.action("set_zero", axis="x")
        pose, runtime = self.controller.pose.path, self.controller.runtime_state.path
        before = (pose.stat().st_mtime_ns, runtime.stat().st_mtime_ns)
        for _ in range(4):
            self.assertEqual(self.client.call("status?live=1")["pose"]["x"]["pos_mm"], 0)
        self.assertEqual((pose.stat().st_mtime_ns, runtime.stat().st_mtime_ns), before)

    def test_slow_live_poll_does_not_reject_operator_action(self):
        self.client.call("connect", {})
        self.controller._simulated_boards.inject(C.X_GET_POS, delay_s=.18)
        done = threading.Event()
        errors = []

        def live_poll():
            try:
                self.client.call("status?live=1")
            except Exception as exc:
                errors.append(exc)
            finally:
                done.set()

        thread = threading.Thread(target=live_poll, daemon=True)
        thread.start()
        deadline = time.monotonic() + 1.0
        while not self.controller._poll_lock.locked() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(self.controller._poll_lock.locked())
        reply = self.client.action("set_zero", axis="y")
        self.assertTrue(reply["homed"])
        self.assertTrue(done.wait(2.0))
        self.assertEqual(errors, [])

    def test_query_and_recover_failures_emit_error_events(self):
        self.client.call("connect", {})
        self.controller._simulated_boards.inject(C.X_GET_POS, result=rpc.Result.DRIVE_ERROR)
        code, payload = self.client.request("/api/action", {"type": "get_pos", "axis": "x"})
        self.assertEqual(code, 400)
        self.assertEqual(json.loads(payload)["error"]["result"], rpc.Result.DRIVE_ERROR)

        self.controller._simulated_boards.inject(C.RECOVER, result=rpc.Result.DRIVE_ERROR)
        code, payload = self.client.request("/api/recover", {})
        self.assertEqual(code, 400)
        self.assertEqual(json.loads(payload)["error"]["result"], rpc.Result.DRIVE_ERROR)

        events = self.client.call("events?after=0")
        errors = [(e.get("step"), e.get("command"), e.get("result"))
                  for e in events if e.get("event") == "error"]
        self.assertIn(("get_pos", "X_GET_POS", rpc.Result.DRIVE_ERROR), errors)
        self.assertIn(("recover", "RECOVER", rpc.Result.DRIVE_ERROR), errors)

    def test_yz_only_mode_skips_x_and_grip_and_does_not_lock_on_limit_hit(self):
        self.assertTrue(self.client.call("mode", {"yz_only": True})["yz_only"])
        self.client.call("connect", {})
        status = self.client.call("status?live=1")
        self.assertIn("y", status["pose"])
        self.assertIn("z", status["pose"])
        self.assertNotIn("x", status["pose"])
        self.assertFalse(any(row[1] == C.X_GET_POS for row in self.controller._simulated_boards.trace))

        self.assertEqual(self.client.request("/api/action", {"type": "get_pos", "axis": "x"})[0], 400)
        self.assertEqual(self.client.request("/api/action", {"type": "grip_get_state"})[0], 400)

        self.controller._simulated_boards.set_switch("y", True)
        code, payload = self.client.request(
            "/api/action", {"type": "move_rel", "axis": "y", "delta_mm": -5, "flags": 0}
        )
        self.assertEqual(code, 400)
        self.assertEqual(json.loads(payload)["error"]["result"], rpc.Result.LIMIT_HIT)

        after = self.client.call("status")
        self.assertEqual(after["device"]["state"], 0)
        self.assertEqual(after["runtime"]["status"], "idle")

        moved = self.client.action("move_rel", axis="y", delta_mm=5, flags=1)
        self.assertGreater(moved["pos_mm"], 4.9)

        stopped = self.client.call("stop", {"ch_mask": 2})
        self.assertEqual(stopped["ch_mask"], 2)
        self.assertEqual(self.client.call("status")["device"]["state"], 0)
