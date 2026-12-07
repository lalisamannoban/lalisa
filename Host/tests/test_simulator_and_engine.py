import threading
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

from fusang.config.loader import load_config
from fusang.domain.commands import ActionStep, CommandType
from fusang.domain.errors import RpcError, StopRequestedError
from fusang.protocol import codes, frames, rpc
from fusang.protocol.codes import Command as C, BoardState as State
from fusang.protocol.simulation import SimulatedBoards
from fusang.runtime.engine import RpcEngine
from fusang.transport.backend import CanFrame
from fusang.transport.simulator import SimulatorBackend
from fusang.workflow.compiler import compile_action
from fusang.workflow.schema import Location

R = rpc.Result


def action(kind, axis=None, **fields):
    return compile_action({"type": kind, **({"axis": axis} if axis else {}), **fields}, Location("test"))


def eventually(predicate, timeout=2):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.005)
    raise AssertionError("condition did not become true")


class EngineTests(unittest.TestCase):
    def setUp(self):
        defaults = load_config()
        self.config = replace(defaults, can=replace(defaults.can, retry_interval_s=.055,
                                                    reply_timeout_s=.4, motion_timeout_s=1.5))
        self.model = SimulatedBoards(self.config, motion_s=.025)
        self.backend = SimulatorBackend(self.model)
        self.engine = RpcEngine(self.backend, self.config)
        self.addCleanup(self.engine.close)
        self.engine.connect()

    def test_hello_heartbeat_release_and_generations(self):
        self.assertEqual(self.engine.generation, 1)
        self.assertEqual(self.engine.get_version(), dict(major=5, minor=0, patch=0, board=1, version=2))
        self.engine.execute(action("set_zero", "x"))
        self.model.set_switch("x", True)
        eventually(lambda: self.engine.status_snapshot().get("sw_mask") == codes.MASK_X)
        self.assertEqual(self.engine.status_snapshot()["homed_mask"], codes.MASK_X)
        self.assertEqual(self.engine.status_snapshot()["slave_online"], 1)
        self.engine.close()
        self.engine.connect()
        self.assertEqual(self.engine.generation, 2)
        self.assertEqual(self.engine.query_status()["homed_mask"], codes.MASK_X)
        self.model.set_slave_online(False)
        eventually(lambda: self.engine.status_snapshot().get("slave_online") == 0)

    def test_idempotent_resend_of_completed_relative_move(self):
        self.model.inject(C.X_MOVE_REL, delay_s=.01, drop_replies=2)
        self.assertEqual(self.engine.execute(action("move_rel", "x", delta_mm=3))["pos_mm"], 3)
        rows = [row for row in self.model.trace if row[1] == C.X_MOVE_REL]
        self.assertEqual([row[0] for row in rows], ["admit", "complete", "retry"])
        self.assertEqual(len({row[2] for row in rows}), 1)
        self.assertEqual(self.engine.execute(action("get_pos", "x"))["pos_mm"], 3)

    def test_parallel_uses_independent_channels_and_routes_out_of_order(self):
        self.engine.execute_parallel([action("home", "x"), action("home", "y"),
                                      action("home", "z"), action("grip_init")])
        self.assertEqual(self.engine.query_status()["homed_mask"], 15)
        self.model.inject(C.Z_MOVE_REL, delay_s=.64)
        self.model.inject(C.GRIP_ROTATE_REL, delay_s=.37)
        z = action("move_rel", "z", delta_mm=15, id="lift")
        grip = action("grip_rotate_rel", angle_deg=-720, id="turn")
        with ThreadPoolExecutor() as pool:
            future = pool.submit(self.engine.execute_parallel, [z, grip])
            eventually(lambda: self.engine.status_snapshot().get("busy_mask") == 0x0C)
            result = future.result(2)
        self.assertEqual([result[0]["pos_mm"], result[1]["angle_deg"]], [15, -720])
        rows = [row for row in self.model.trace if row[1] in (C.Z_MOVE_REL, C.GRIP_ROTATE_REL)]
        self.assertEqual([(row[0], row[1]) for row in rows if row[0] != "retry"],
                         [("admit", C.Z_MOVE_REL), ("admit", C.GRIP_ROTATE_REL),
                          ("complete", C.GRIP_ROTATE_REL), ("complete", C.Z_MOVE_REL)])
        self.assertLess(rows[1][3] - rows[0][3], .10)
        heartbeats = [row[3] for row in self.model.trace if row[0] == "heartbeat"
                      and rows[1][3] < row[3] < rows[-1][3]]
        self.assertGreaterEqual(len(heartbeats), 2)
        self.assertAlmostEqual(heartbeats[1] - heartbeats[0], rpc.HEARTBEAT_S, delta=.10)

    def test_busy_stop_channel_and_recover_keep_home(self):
        self.engine.execute_parallel([action("set_zero", "x"), action("set_zero", "z")])
        self.model.inject(C.X_MOVE_REL, delay_s=.45)
        self.model.inject(C.Z_MOVE_REL, delay_s=.65)
        with ThreadPoolExecutor() as pool:
            x = pool.submit(self.engine.execute, action("move_rel", "x", delta_mm=1))
            z = pool.submit(self.engine.execute, action("move_rel", "z", delta_mm=2))
            eventually(lambda: self.engine.query_status()["busy_mask"] == 5)
            with self.assertRaises(RpcError) as caught:
                self.engine.execute(action("get_pos", "z"))
            self.assertEqual((caught.exception.result, caught.exception.details["phase"]),
                             (R.BUSY, rpc.REJECTED))
            reply = self.engine.stop(codes.MASK_Z)
            self.assertEqual(reply["ch_mask"], codes.MASK_Z)
            with self.assertRaises(StopRequestedError):
                z.result(2)
            self.assertEqual(x.result(2)["pos_mm"], 1)
        self.assertEqual(self.engine.stop()["state"], State.STOPPED)
        with self.assertRaises(RpcError) as caught:
            self.engine.execute(action("move_rel", "x", delta_mm=1))
        self.assertEqual(caught.exception.result, R.FAULT_LOCKED)
        self.assertEqual(self.engine.recover()["state"], State.READY)
        self.assertEqual(self.engine.query_status()["homed_mask"], 5)

    def test_relative_before_home_and_switch_protection(self):
        with self.assertRaises(RpcError) as caught:
            self.engine.execute(action("move_abs", "x", target_mm=10))
        self.assertEqual(caught.exception.result, R.NOT_READY)
        self.assertFalse(self.engine.execute(action("move_rel", "x", delta_mm=2))["homed"])
        self.model.set_switch("x", True)
        for delta, flags in ((-1, 1), (1, 0)):
            with self.assertRaises(RpcError) as caught:
                self.engine.execute(action("move_rel", "x", delta_mm=delta, flags=flags))
            self.assertEqual(caught.exception.result, R.LIMIT_HIT)
        self.assertEqual(self.engine.execute(action("move_rel", "x", delta_mm=1, flags=1))["pos_mm"], 3)
        self.engine.execute(action("set_zero", "x"))
        with self.assertRaises(RpcError) as caught:
            self.engine.execute(action("move_rel", "x", delta_mm=-.001))
        self.assertEqual(caught.exception.result, R.RANGE)

    def test_fault_and_timeout_stop_the_other_branch(self):
        self.engine.execute_parallel([action("home", "z"), action("grip_init")])
        z = action("move_rel", "z", delta_mm=15, id="lift")
        grip = action("grip_rotate_rel", angle_deg=30, id="rotation")
        for failure in (dict(result=R.DRIVE_ERROR), dict(timeout=True)):
            self.model.inject(C.Z_MOVE_REL, delay_s=1)
            self.model.inject(C.GRIP_ROTATE_REL, **failure)
            begin = time.monotonic()
            with self.assertRaises(RpcError) as caught:
                self.engine.execute_parallel([z, grip], timeout_s=.2 if "timeout" in failure else 1.1)
            expected_branch = "lift" if "timeout" in failure else "rotation"
            self.assertEqual(caught.exception.details["branch"], expected_branch)
            self.assertEqual(caught.exception.result, failure.get("result", R.TIMEOUT))
            self.assertLess(time.monotonic() - begin, .7)
            self.assertEqual(self.engine.query_status()["state"], State.STOPPED)
            self.assertEqual(self.engine.execute(action("get_pos", "z"))["pos_mm"], 0)
            self.engine.recover()
        self.model.inject(C.Z_MOVE_REL, delay_s=.2)
        self.model.inject(C.GRIP_ROTATE_REL, timeout=True)
        with self.assertRaises(RpcError) as caught:
            self.engine.execute_parallel([z, grip], timeout_s=.36)
        self.assertEqual(caught.exception.details["branch"], "rotation")
        self.assertEqual(self.engine.query_status()["state"], State.STOPPED)

    def test_parallel_stop_on_rejection_and_user_request(self):
        self.engine.execute(action("home", "z"))
        z = action("move_rel", "z", delta_mm=20, id="lift")
        grip = action("grip_rotate_rel", angle_deg=-360, id="turn")
        self.model.inject(C.Z_MOVE_REL, delay_s=.6)
        with self.assertRaises(RpcError) as caught:
            self.engine.execute_parallel([z, action("move_abs", "x", target_mm=1, id="unhomed")])
        self.assertEqual(caught.exception.details["branch"], "unhomed")
        self.assertEqual(caught.exception.details["phase"], rpc.REJECTED)
        self.assertEqual(self.engine.query_status()["state"], State.STOPPED)
        self.engine.recover()
        self.engine.execute(action("grip_init"))
        self.model.inject(C.Z_MOVE_REL, delay_s=.7)
        self.model.inject(C.GRIP_ROTATE_REL, delay_s=.7)
        stop = threading.Event()
        with ThreadPoolExecutor() as pool:
            future = pool.submit(self.engine.execute_parallel, [z, grip], stop_event=stop)
            eventually(lambda: self.engine.query_status()["busy_mask"] == 12)
            stop.set()
            with self.assertRaises(StopRequestedError):
                future.result(1)
        self.assertEqual(self.engine.query_status()["state"], State.STOPPED)

    def test_servo_quantization_and_negative_unhomed_jog(self):
        negative = self.engine.execute(action("move_rel", "x", delta_mm=-1))
        self.assertEqual(negative["pos_mm"], -1)
        self.assertFalse(negative["homed"])
        self.engine.execute(action("home", "y"))
        result = self.engine.execute(action("move_abs", "y", target_mm=1))
        self.assertEqual(result["pos_mm"], .995)
        self.assertEqual(self.engine.execute(action("get_pos", "y"))["pos_mm"], .995)

    def test_unconfirmed_stop_releases_watchdog(self):
        self.model.inject(C.STOP, timeout=True)
        with self.assertRaises(RpcError) as caught:
            self.engine.stop()
        self.assertEqual(caught.exception.result, R.TIMEOUT)
        self.assertFalse(self.engine.connected)
        self.engine.connect()
        self.assertEqual(self.engine.query_status()["state"], State.FAULT)
        self.engine.recover()

    def test_stop_during_recovery_cancels_the_whole_machine(self):
        self.engine.execute(action("set_zero", "x"))
        self.model.inject(C.RECOVER, delay_s=.5)
        with ThreadPoolExecutor() as pool:
            recovery = pool.submit(self.engine.recover)
            eventually(lambda: any(row[:2] == ("admit", C.RECOVER) for row in self.model.trace))
            with self.assertRaises(RpcError) as caught:
                self.engine.execute(action("move_rel", "x", delta_mm=1))
            self.assertEqual(caught.exception.result, R.BUSY)
            reply = self.engine.stop(codes.MASK_X)
            self.assertEqual((reply["ch_mask"], reply["state"]), (codes.MASK_X, State.STOPPED))
            with self.assertRaises(StopRequestedError):
                recovery.result(1)
        with self.assertRaises(RpcError) as caught:
            self.engine.execute(action("move_rel", "z", delta_mm=1))
        self.assertEqual(caught.exception.result, R.FAULT_LOCKED)
        self.assertEqual(self.engine.recover()["state"], State.READY)
        self.assertEqual(self.engine.query_status()["homed_mask"], codes.MASK_X)

    def test_recovery_reply_timeout_sends_stop_without_waiting_for_the_lease(self):
        self.model.inject(C.RECOVER, timeout=True)
        with self.assertRaises(RpcError) as caught:
            self.engine.recover()
        self.assertEqual(caught.exception.result, R.TIMEOUT)
        self.assertEqual(self.engine.query_status()["state"], State.STOPPED)
        self.assertTrue(any(row[:2] == ("admit", C.STOP) for row in self.model.trace))
        self.assertEqual(self.engine.recover()["state"], State.READY)

    def test_status_led_and_grip_round_trip(self):
        self.assertEqual(self.engine.set_led(255, 20, 0, mode=1, index=21)["r"], 85)
        self.assertEqual(self.model.leds[21], (85, 20, 0))
        self.engine.execute(action("grip_init"))
        self.model.inject(C.GRIP_ROTATE_ABS, stall=True)
        self.assertEqual(self.engine.execute(action("grip_rotate_abs", angle_deg=123.4))["rotation_state"], 4)
        self.assertEqual(self.engine.execute(action("grip_get_angle"))["angle_deg"], 123.4)
        self.engine.execute(action("grip_set_param", param_id=5, value=0))
        self.model.inject(C.GRIP_ROTATE_REL, stall=True)
        self.assertEqual(self.engine.execute(action("grip_rotate_rel", angle_deg=-3.4))["rotation_state"], 0)

    def test_direct_slave_session(self):
        cfg = replace(self.config, can=replace(self.config.can, board=2))
        with RpcEngine(SimulatorBackend(SimulatedBoards(cfg)), cfg) as engine:
            self.assertEqual(engine.get_version()["board"], 2)
            with self.assertRaises(RpcError) as caught:
                engine.execute(action("get_pos", "x"))
            self.assertEqual(caught.exception.result, R.BAD_COMMAND)
            with self.assertRaises(RpcError) as caught:
                engine.set_led(255, 0, 0)
            self.assertEqual(caught.exception.result, R.BAD_COMMAND)
            self.assertTrue(engine.execute(action("home", "y"))["homed"])

    def test_out_of_range_parameter_is_a_worker_failure(self):
        for command, kind, channel, param_id, value in (
                (C.X_SET_MOTION, CommandType.SET_MOTION, codes.Channel.X, 0, 1),
                (C.X_SET_MOTION, CommandType.SET_MOTION, codes.Channel.X, 4, 2),
                (C.GRIP_SET_PARAM, CommandType.GRIP_SET_PARAM, codes.Channel.GRIP, 4, 599)):
            with self.subTest(command=command, param_id=param_id):
                payload = frames.encode_request(command, param_id=param_id, value=value)
                request = ActionStep("raw_param", "", kind, channel, payload)
                with self.assertRaises(RpcError) as caught:
                    self.engine.execute(request)
                self.assertEqual((caught.exception.result, caught.exception.details["phase"]),
                                 (R.RANGE, rpc.FAILED))

    def test_cache_pins_active_records_and_watchdog_stops(self):
        model = SimulatedBoards(self.config, motion_s=20)
        start = time.monotonic()
        hello = CanFrame(0x701, rpc.hello_request(5), False)
        generation = model.receive(hello, start)[0].data[4]

        def request(seq, cmd, **args):
            return model.receive(CanFrame(rpc.encode_id(1, generation, seq),
                                          frames.encode_request(cmd, **args)), start)[0].data

        move = request(1, C.X_MOVE_REL, delta_mm=1)
        self.assertEqual(move[0], rpc.ACCEPTED)
        for i in range(2, 2 * rpc.CACHE_SIZE):
            self.assertEqual(request(i, C.STATUS)[0], rpc.COMPLETED)
        self.assertEqual(request(1, C.X_MOVE_REL, delta_mm=1), move)
        self.assertEqual(request(1, C.X_MOVE_REL, delta_mm=2)[2], R.BAD_COMMAND)
        self.assertEqual(request(2, C.STATUS)[2], R.STALE)
        failed = model.tick(start + rpc.TIMEOUT_S + .001)
        self.assertEqual(failed[0].data[:3], bytes((rpc.FAILED, C.X_MOVE_REL, R.TIMEOUT)))
        self.assertFalse(model.receive(hello, start + 3))
        restart = model.receive(CanFrame(0x701, rpc.hello_request(6), False), start + 3)[0].data
        self.assertEqual((restart[4], restart[5]), (2, State.FAULT))
