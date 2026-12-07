import ctypes
import os
import struct
import subprocess
import sys
import tempfile
import textwrap
import unittest
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from fusang.config.loader import load_config
from fusang.domain.errors import TransportError
from fusang.transport.backend import CanFrame
from fusang.transport.controlcan import ControlCanBackend, InitConfig, NativeFrame, PE_X64, PE_X86, pe_machine
from fusang.transport.socketcan import CAN_EFF_FLAG, CAN_FRAME, pack_frame, unpack_frame

HOST = Path(__file__).resolve().parents[1]


def fake_pe(path, machine):
    data = bytearray(70)
    data[:2] = b"MZ"
    struct.pack_into("<I", data, 60, 64)
    struct.pack_into("<4sH", data, 64, b"PE\0\0", machine)
    path.write_bytes(data)


class CanTransportTests(unittest.TestCase):
    def test_socketcan_eff_round_trip(self):
        for frame in (CanFrame(0x701, b"12345678", False), CanFrame(0x10001011, b"12345678")):
            wire = pack_frame(frame)
            identifier, length, data = CAN_FRAME.unpack(wire)
            flag = CAN_EFF_FLAG if frame.extended else 0
            self.assertEqual((identifier, length, data), (frame.arbitration_id | flag, 8, frame.data))
            self.assertEqual(unpack_frame(wire), frame)
        self.assertIsNone(unpack_frame(CAN_FRAME.pack(0x40000701, 8, b"12345678")))

    def test_pe_machine_detection_and_native_abi(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "ControlCAN.dll"
            for machine in (PE_X64, PE_X86):
                fake_pe(path, machine)
                self.assertEqual(pe_machine(path), machine)
            path.write_bytes(b"MZ")
            with self.assertRaises(TransportError):
                pe_machine(path)
            path.unlink()
            with self.assertRaises(TransportError):
                pe_machine(path)
        self.assertEqual(ctypes.sizeof(NativeFrame), 24)
        self.assertEqual(NativeFrame.extended.offset, 11)
        self.assertEqual(ctypes.sizeof(InitConfig), 16)
        self.assertEqual(InitConfig.filter.offset, 12)

    def test_fake_bridge_subprocess_standard_and_extended(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            dll = root / "ControlCAN.dll"
            trace = root / "commands.txt"
            fake_pe(dll, PE_X86)
            program = root / "bridge_test.py"
            program.write_text(textwrap.dedent("""\
                import pathlib
                import sys

                trace = pathlib.Path(sys.argv[1])
                assert sys.argv[2] == '--dll' and pathlib.Path(sys.argv[3]).name == 'ControlCAN.dll'
                for message in sys.stdin:
                    words = message.split()
                    with trace.open('a', encoding='ascii') as log:
                        log.write(message)
                    if words == ['OPEN', '4', '17', '1', '500000']:
                        print('OK OPEN', flush=True)
                    elif words[0] == 'TX':
                        print('RX ' + ' '.join(words[1:]), flush=True)
                    elif words == ['CLOSE']:
                        print('OK CLOSE', flush=True)
                    elif words == ['QUIT']:
                        break
                    else:
                        print('ERR OPEN malformed request', flush=True)
            """), encoding="utf-8")
            opts = replace(load_config().can, device_index=17, channel=1)
            with patch("fusang.transport.controlcan.ct.sizeof", return_value=8):
                bridge = ControlCanBackend(opts, dll_path=dll, bridge_path=[sys.executable, program, trace])
                bridge.connect()
            try:
                for frame in (CanFrame(0x701, bytes.fromhex("1122334402000000"), False),
                              CanFrame(0x10001011, bytes.fromhex("FA00000000000000"))):
                    bridge.send(frame)
                    self.assertEqual(bridge.recv(1), frame)
                self.assertIsNone(bridge.recv(.02))
            finally:
                bridge.close()
            self.assertEqual(trace.read_text(encoding="ascii").splitlines(),
                             ["OPEN 4 17 1 500000", "TX S 701 1122334402000000",
                              "TX E 10001011 FA00000000000000", "CLOSE", "QUIT"])

    @unittest.skipUnless(os.name == "nt", "ControlCanBridge.exe requires Windows")
    def test_real_x86_bridge_self_test(self):
        exe = HOST / "bridge" / "ControlCanBridge.exe"
        self.assertEqual(pe_machine(exe), PE_X86)
        result = subprocess.run([str(exe), "--self-test"], text=True, capture_output=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(result.stdout.strip(), "OK SELF-TEST x86")
