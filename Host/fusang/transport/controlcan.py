import ctypes as ct
import os
import queue
import struct
import subprocess
import threading
import time
from collections import deque
from pathlib import Path

from ..config.defaults import CAN_TIMINGS
from ..domain.errors import TransportError
from .backend import CanBackend, CanFrame
from .lock import BusLock

PE_X86 = 0x014C
PE_X64 = 0x8664


def pe_machine(path):
    try:
        with Path(path).open("rb") as stream:
            header = stream.read(64)
            if len(header) != 64 or header[:2] != b"MZ":
                raise ValueError("DOS 头无效")
            stream.seek(struct.unpack_from("<I", header, 60)[0])
            pe = stream.read(6)
            if len(pe) != 6 or pe[:4] != b"PE\0\0":
                raise ValueError("PE 头无效")
            return struct.unpack_from("<H", pe, 4)[0]
    except (OSError, ValueError) as exc:
        raise TransportError(f"无法读取 {path} 的 PE 机器字：{exc}") from exc


class NativeFrame(ct.Structure):
    _fields_ = [("id", ct.c_uint32), ("timestamp", ct.c_uint32),
                ("time_flag", ct.c_uint8), ("send_type", ct.c_uint8),
                ("remote", ct.c_uint8), ("extended", ct.c_uint8), ("length", ct.c_uint8),
                ("data", ct.c_uint8 * 8), ("reserved", ct.c_uint8 * 3)]


class InitConfig(ct.Structure):
    _fields_ = [("acceptance_code", ct.c_uint32), ("acceptance_mask", ct.c_uint32),
                ("reserved", ct.c_uint32), ("filter", ct.c_uint8), ("timing0", ct.c_uint8),
                ("timing1", ct.c_uint8), ("mode", ct.c_uint8)]


class _Native:
    def __init__(self, config, path):
        self.path = path
        self.config = config
        self.device = (config.device_type, config.device_index)
        self.channel = (*self.device, config.channel)
        self.dll = None
        self.opened = False
        self.buffer = (NativeFrame * 64)()
        self.received = deque()

    def connect(self):
        try:
            self.dll = ct.WinDLL(str(self.path))
            u32 = ct.c_uint32
            dev = [u32, u32]
            chan = [u32, u32, u32]
            signatures = {
                "OpenDevice": dev + [u32], "CloseDevice": dev,
                "InitCAN": chan + [ct.POINTER(InitConfig)], "StartCAN": chan,
                "Transmit": chan + [ct.POINTER(NativeFrame), u32],
                "Receive": chan + [ct.POINTER(NativeFrame), u32, ct.c_int],
            }
            for name, args in signatures.items():
                function = getattr(self.dll, "VCI_" + name)
                function.argtypes = args
                function.restype = ct.c_int
            if self.dll.VCI_OpenDevice(*self.device, 0) != 1:
                raise TransportError("打开 USBCAN 设备失败")
            self.opened = True
            timing = CAN_TIMINGS[self.config.bitrate]
            cfg = InitConfig(0, 0xFFFFFFFF, 0, 1, *timing, 0)
            if (self.dll.VCI_InitCAN(*self.channel, ct.byref(cfg)) != 1 or
                    self.dll.VCI_StartCAN(*self.channel) != 1):
                raise TransportError("初始化或启动 CAN 通道失败")
        except (OSError, AttributeError) as exc:
            raise TransportError(f"加载或调用 ControlCAN.dll 失败：{exc}") from exc

    def close(self):
        if self.opened:
            self.opened = False
            self.dll.VCI_CloseDevice(*self.device)
        self.received.clear()
        self.dll = None

    def send(self, frame):
        native = NativeFrame(id=frame.arbitration_id, send_type=1, extended=int(frame.extended),
                             length=len(frame.data))
        native.data[:len(frame.data)] = frame.data
        if self.dll.VCI_Transmit(*self.channel, ct.byref(native), 1) != 1:
            raise TransportError("ControlCAN 发送失败")

    def recv(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while not self.received:
            count = self.dll.VCI_Receive(*self.channel, self.buffer, len(self.buffer), 0)
            if not 0 <= count <= len(self.buffer):
                raise TransportError("ControlCAN 接收失败")
            for item in self.buffer[:count]:
                if not item.remote and item.extended <= 1 and item.length <= 8:
                    try:
                        frame = CanFrame(item.id, bytes(item.data[:item.length]), bool(item.extended))
                    except ValueError:
                        continue
                    self.received.append(frame)
            if self.received:
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            time.sleep(min(remaining, 0.005))
        return self.received.popleft()


class _Bridge:
    def __init__(self, config, command, dll):
        self.config = config
        self.command = command
        self.dll = dll
        self.proc = None
        self.reader = None
        self.frames = queue.Queue()
        self.responses = queue.Queue()
        self.write_lock = threading.Lock()

    def connect(self):
        try:
            self.proc = subprocess.Popen([*self.command, "--dll", str(self.dll)],
                                         stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL, text=True, encoding="ascii",
                                         errors="replace", bufsize=1,
                                         creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
        except OSError as exc:
            raise TransportError(f"无法启动 ControlCAN 桥接器：{exc}") from exc
        self.reader = threading.Thread(target=self._read, name="controlcan-stdout", daemon=True)
        self.reader.start()
        c = self.config
        self._write(f"OPEN {c.device_type} {c.device_index} {c.channel} {c.bitrate}")
        try:
            response = self.responses.get(timeout=c.handshake_timeout_s)
        except queue.Empty as exc:
            raise TransportError("ControlCAN 桥接器 OPEN 超时") from exc
        if response != "OK OPEN":
            raise TransportError(f"ControlCAN 桥接器打开失败：{response}")

    def _read(self):
        try:
            for line in self.proc.stdout:
                line = line.strip()
                if line.startswith("RX "):
                    try:
                        _, kind, identifier, payload = line.split()
                        if kind not in ("S", "E") or len(payload) != 16:
                            raise ValueError("帧类型或长度错误")
                        frame = CanFrame(int(identifier, 16), bytes.fromhex(payload), kind == "E")
                    except ValueError as exc:
                        self.frames.put(TransportError(f"桥接器 RX 格式错误：{exc}"))
                    else:
                        self.frames.put(frame)
                elif line.startswith("ERR OPEN") or line.startswith("OK "):
                    self.responses.put(line)
                elif line.startswith("ERR "):
                    self.frames.put(TransportError(f"ControlCAN 桥接器：{line}"))
                else:
                    self.frames.put(TransportError(f"ControlCAN 桥接器输出格式错误：{line}"))
        finally:
            message = "ControlCAN 桥接进程退出"
            self.responses.put(message)
            self.frames.put(TransportError(message))

    def _write(self, line):
        with self.write_lock:
            try:
                self.proc.stdin.write(line + "\n")
                self.proc.stdin.flush()
            except (OSError, ValueError) as exc:
                raise TransportError(f"写入 ControlCAN 桥接器失败：{exc}") from exc

    def send(self, frame):
        if len(frame.data) != 8:
            raise TransportError("ControlCAN 桥接协议要求 8 字节载荷")
        kind = "E" if frame.extended else "S"
        self._write(f"TX {kind} {frame.arbitration_id:X} {frame.data.hex().upper()}")

    def recv(self, timeout_s):
        try:
            item = self.frames.get(timeout=timeout_s)
        except queue.Empty:
            return None
        if isinstance(item, TransportError):
            raise item
        return item

    def close(self):
        if self.proc is None:
            return
        try:
            if self.proc.poll() is None:
                try:
                    self._write("CLOSE\nQUIT")
                    self.proc.wait(timeout=2)
                except (TransportError, subprocess.TimeoutExpired):
                    self.proc.kill()
                    self.proc.wait()
        finally:
            if self.reader is not None:
                self.reader.join()
            self.proc.stdin.close()
            self.proc.stdout.close()
            self.proc = None


class ControlCanBackend(CanBackend):
    def __init__(self, config, *, dll_path=None, bridge_path=None):
        self.config = config
        self.dll_path = Path(dll_path or config.dll_path).resolve()
        selected = bridge_path or config.bridge_path
        self.bridge_command = ([str(part) for part in selected] if isinstance(selected, (list, tuple))
                               else [str(Path(selected).resolve())])
        self._lock = BusLock.for_bus(f"controlcan:{config.device_type}:{config.device_index}")
        self._adapter = None

    def connect(self):
        target = pe_machine(self.dll_path)
        python = PE_X64 if ct.sizeof(ct.c_void_p) == 8 else PE_X86
        if target == python and os.name == "nt":
            adapter = _Native(self.config, self.dll_path)
        elif python == PE_X64 and target == PE_X86:
            adapter = _Bridge(self.config, self.bridge_command, self.dll_path)
        else:
            raise TransportError(f"当前进程无法加载 DLL 机器字 0x{target:04X}")
        self._lock.acquire()
        self._adapter = adapter
        try:
            adapter.connect()
        except BaseException:
            self.close()
            raise

    def close(self):
        try:
            if self._adapter is not None:
                self._adapter.close()
                self._adapter = None
        finally:
            self._lock.close()

    def _require_adapter(self):
        if self._adapter is None:
            raise TransportError("ControlCAN 尚未连接")
        return self._adapter

    def send(self, frame):
        self._require_adapter().send(frame)

    def recv(self, timeout_s):
        return self._require_adapter().recv(timeout_s)
