import re
import unittest
from pathlib import Path

from fusang.protocol import codes, frames, rpc
from fusang.protocol.codes import Command as C

ROOT = Path(__file__).resolve().parents[2]


def constants(path):
    text = (ROOT / path).read_text(encoding="utf-8")
    values = {}
    for key, value in re.findall(r"^\s*([A-Z][A-Z0-9_]+)\s*=\s*(0x[0-9A-Fa-f]+|[0-9]+)", text, re.M):
        values[key] = int(value, 0)
    for key, expr in re.findall(r"^#define ([A-Z][A-Z0-9_]+) ([^\n]+)", text, re.M):
        if re.fullmatch(r"[A-Z0-9xa-f_()<>| \t]+", expr):
            expr = re.sub(r"\b(0x[0-9A-Fa-f]+|[0-9]+)[UL]+\b", r"\1", expr)
            values[key] = eval(expr, {"__builtins__": {}}, values)
    return values


class ProtocolTests(unittest.TestCase):
    def test_header_constants(self):
        commands = constants("Shared/protocol/commands.h")
        states = constants("Shared/control/board_state.h")
        wire = constants("Shared/protocol/rpc.h")
        for header, prefix, enum in (
            (commands, "CMD_", codes.Command), (commands, "RPC_CH_", codes.Channel),
            (commands, "MOTION_PARAM_", codes.MotionParam), (commands, "GRIP_PARAM_", codes.GripParam),
            (states, "BOARD_", codes.BoardState), (wire, "RPC_", rpc.Phase), (wire, "RPC_", rpc.Result),
        ):
            expected = {key[len(prefix):]: value for key, value in header.items()
                        if key.startswith(prefix)}
            if enum is codes.Command:
                expected = {key: value for key, value in expected.items()
                            if not key.startswith(("POS_", "MOVE_ALLOW_", "LED_MAX_", "LED_COUNT"))}
            if enum in (rpc.Phase, rpc.Result):
                excluded = ({"OK", "BUSY", "NOT_READY", "RANGE", "FAULT_LOCKED", "BAD_COMMAND",
                             "STALE", "CANCELLED", "TIMEOUT", "DRIVE_ERROR", "LIMIT_HIT"} if enum is rpc.Phase else
                            {"ACCEPTED", "COMPLETED", "REJECTED", "FAILED", "PROGRESS", "HEARTBEAT"})
                expected = {key: value for key, value in expected.items() if key not in excluded and key not in
                            {"VERSION", "MARKER", "REPLY_BIT", "SEQUENCE_MASK", "HELLO_REQUEST",
                             "HELLO_REPLY", "CACHE_SIZE", "HEARTBEAT_MS", "TIMEOUT_MS",
                             "RECOVERY_TIMEOUT_MS", "PAYLOAD_SIZE"}}
            self.assertEqual({item.name: item.value for item in enum}, expected, enum.__name__)

        for key in ("MASK_X", "MASK_Y", "MASK_Z", "MASK_GRIP", "BUSY_MASK_ALL",
                    "HOMED_MASK_ALL", "SW_MASK_ALL", "SLAVE_MASK", "BOARD_MASTER", "BOARD_SLAVE",
                    "MOTION_CHANNELS"):
            self.assertEqual(getattr(codes, key), commands["RPC_" + key])
        for key in ("MOVE_ALLOW_SW_EXIT", "POS_HOMED", "POS_SW", "POS_FAULT", "LED_COUNT",
                    "LED_MAX_COMPONENT"):
            self.assertEqual(getattr(codes, key), commands["CMD_" + key])
        self.assertEqual(codes.FW_VERSION, tuple(commands["FW_VERSION_" + suffix]
                                                for suffix in ("MAJOR", "MINOR", "PATCH")))
        for key in ("VERSION", "MARKER", "REPLY_BIT", "SEQUENCE_MASK", "HELLO_REQUEST",
                    "HELLO_REPLY", "CACHE_SIZE", "PAYLOAD_SIZE"):
            self.assertEqual(getattr(rpc, key), wire["RPC_" + key])
        for key in ("HEARTBEAT", "TIMEOUT", "RECOVERY_TIMEOUT"):
            self.assertEqual(getattr(rpc, key + "_S") * 1000, wire["RPC_" + key + "_MS"])
        self.assertEqual(set(rpc.RESULTS), set(rpc.Result))
        self.assertEqual(set(codes.BOARD_NAMES), set(codes.BoardState))

    def test_identifiers_and_session(self):
        self.assertEqual(rpc.encode_id(2, 0xA5, 0x1234, True), 0x19234A52)
        for seq in (0, 1, 42, 32767):
            for reply in (False, True):
                for board in (1, 2):
                    identifier = rpc.encode_id(board, 255, seq, reply)
                    self.assertEqual(rpc.decode_id(identifier), (board, 255, seq, reply))
                    with self.assertRaises(ValueError):
                        rpc.decode_id(identifier, reply=not reply)
        for wrong in (0x710, 0x30000000, 0x90000001):
            with self.assertRaises(ValueError):
                rpc.decode_id(wrong)
        self.assertEqual(rpc.hello_request(0x11223344), bytes.fromhex("11 22 33 44 02 00 00 00"))
        response = rpc.hello_reply(0x11223344, 5, 3, 9)
        self.assertEqual(response.hex(), "1122334405030902")
        self.assertEqual(rpc.decode_hello_reply(response), (0x11223344, 5, 3, 9))
        self.assertEqual(rpc.result_frame(C.Z_MOVE_REL, rpc.FAILED, rpc.Result.CANCELLED, 3, 0),
                         bytes.fromhex("A3 32 07 03 00 00 00 00"))

    def test_every_axis_command(self):
        sample = (
            ({"mode": 1, "speed_rpm": 300}, "01 01 2C 00 00 00 00", {"pos_mm": 0, "flags": 1}, "000000000100"),
            ({"target_mm": 42.125, "speed_rpm": 600, "flags": 1}, "00 00 A4 8D 02 58 01",
             {"pos_mm": 42.125, "flags": 1}, "0000A48D0100"),
            ({"delta_mm": -15, "speed_rpm": 800, "flags": 0}, "FF FF C5 68 03 20 00",
             {"pos_mm": -15, "flags": 0}, "FFFFC5680000"),
            ({}, "00 00 00 00 00 00 00", {"pos_mm": 0, "flags": 1}, "000000000100"),
            ({}, "00 00 00 00 00 00 00", {"pos_mm": -0.125, "flags": 7}, "FFFFFF830700"),
            ({"param_id": 4, "value": -1, "save_eeprom": 1}, "04 FF FF FF FF 01 00",
             {"param_id": 4, "value": -1}, "04FFFFFFFF00"),
            ({"param_id": 5}, "05 00 00 00 00 00 00", {"param_id": 5, "value": 450000}, "050006DDD000"),
            ({"action": 2}, "02 00 00 00 00 00 00", {"action": 2, "drive_ok": 1}, "020100000000"),
        )
        for axis in range(3):
            for op, (args, payload, result, response) in enumerate(sample):
                command = C(((axis + 1) << 4) | op)
                with self.subTest(command=command.name):
                    self.assertEqual(codes.channel_of(command), axis)
                    self.round_trip(command, args, payload, result, response)

    def round_trip(self, command, args, payload, result, response):
        request = frames.encode_request(command, **args)
        self.assertEqual(request, bytes((command,)) + bytes.fromhex(payload))
        decoded, actual = frames.decode_request(request)
        self.assertEqual(decoded, command)
        self.assertEqual(actual, args)
        completion = frames.encode_completed(command, **result)
        self.assertEqual(completion, bytes((rpc.COMPLETED, command)) + bytes.fromhex(response))
        decoded, actual = frames.decode_completed(completion)
        self.assertEqual(decoded, command)
        self.assertEqual({key: actual[key] for key in result}, result)

    def test_every_grip_and_control_command(self):
        status = dict(state=1, fault=0, busy_mask=12, homed_mask=15, sw_mask=5, slave_online=1)
        blank = "00000000000000"
        fixtures = {
            C.GRIP_INIT: ({}, blank, {"init_state": 5}, "050000000000"),
            C.GRIP_CLAMP: ({"distance_mm": 7.5, "speed_mm_s": 12.3, "current_a": 0.3, "flags": 0},
                           "02EE007B012C00", {"clamp_state": 2, "distance_mm": 7.5}, "0202EE000000"),
            C.GRIP_ROTATE_ABS: ({"angle_deg": 720, "speed_dps": 360, "current_a": 1.2},
                                "00001C20016878", {"rotation_state": 4, "angle_deg": 720}, "0400001C2000"),
            C.GRIP_ROTATE_REL: ({"angle_deg": -720, "speed_dps": 360, "current_a": 1.2},
                                "FFFFE3E0016878", {"rotation_state": 0, "angle_deg": -720}, "00FFFFE3E000"),
            C.GRIP_GET_STATE: ({}, blank, {"init_state": 5, "clamp_state": 2, "rotation_state": 4,
                                          "distance_mm": 10.01}, "05020403E900"),
            C.GRIP_GET_ANGLE: ({}, blank, {"rotation_state": 0, "angle_deg": -0.1}, "00FFFFFFFF00"),
            C.GRIP_SET_PARAM: ({"param_id": 4, "value": 1200}, "04000004B00000",
                               {"param_id": 4, "value": 1200}, "04000004B000"),
            C.GRIP_GET_PARAM: ({"param_id": 5}, "05000000000000", {"param_id": 5, "value": 1}, "050000000100"),
            C.LED_SET: ({"mode": 1, "r": 85, "g": 20, "b": 0, "index": 21}, "01551400150000",
                        {"mode": 1, "r": 85, "g": 20, "b": 0, "index": 21}, "015514001500"),
            C.RELEASE: ({}, blank, {}, "000000000000"),
            C.FAULT_STOP: ({"reason": 9}, "09000000000000", {"reason": 9, "state": 4}, "090400000000"),
            C.RECOVER: ({}, blank, {"state": 0, "fault": 0}, "000000000000"),
            C.STOP: ({"ch_mask": 4}, "04000000000000", {"ch_mask": 4, "state": 1}, "040100000000"),
            C.VERSION: ({}, blank, {"major": 5, "minor": 0, "patch": 0, "board": 1, "version": 2}, "050000010200"),
            C.STATUS: ({}, blank, status, "01000C0F0501"),
        }
        self.assertEqual(set(fixtures), {cmd for cmd in C if cmd >= C.GRIP_INIT} - {C.HEARTBEAT})
        for cmd, fixture in fixtures.items():
            with self.subTest(command=cmd.name):
                self.round_trip(cmd, *fixture)
                self.assertEqual(codes.channel_of(cmd), codes.Channel.GRIP if cmd < C.LED_SET else
                                 codes.Channel.CONTROL)
        self.assertEqual(frames.encode_request(C.HEARTBEAT), bytes.fromhex("F8" + blank))
        self.assertEqual(frames.decode_request(bytes.fromhex("F8" + blank)), (C.HEARTBEAT, {}))
        heartbeat = frames.encode_heartbeat(status)
        self.assertEqual(heartbeat.hex(), "f801000c0f050100")
        self.assertEqual({key: frames.decode_heartbeat(heartbeat)[key] for key in status}, status)
        self.assertEqual(codes.channel_of(0x38), codes.Channel.INVALID)

    def test_precision_and_reserved_bits(self):
        self.assertEqual(frames.encode_request(C.X_MOVE_REL, delta_mm=-0.0005).hex(), "12ffffffff000000")
        self.assertEqual(frames.encode_request(C.GRIP_ROTATE_REL, angle_deg=1).hex(), "430000000a000000")
        with self.assertRaises(ValueError):
            frames.decode_request(bytes.fromhex("12000000000000"))
        with self.assertRaises(ValueError):
            frames.decode_request(bytes.fromhex("FA00000000000001"))
        with self.assertRaisesRegex(ValueError, "current_a"):
            frames.encode_request(C.GRIP_CLAMP, distance_mm=3, current_a=float("inf"))
