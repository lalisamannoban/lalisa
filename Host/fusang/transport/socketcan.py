import select
import socket
import struct
import time

from ..domain.errors import TransportError
from .backend import CanBackend, CanFrame
from .lock import BusLock

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_FRAME = struct.Struct("=IB3x8s")


def pack_frame(frame):
    identifier = frame.arbitration_id | (CAN_EFF_FLAG if frame.extended else 0)
    return CAN_FRAME.pack(identifier, len(frame.data), frame.data)


def unpack_frame(data):
    identifier, length, payload = CAN_FRAME.unpack(data)
    if identifier & (CAN_RTR_FLAG | CAN_ERR_FLAG) or length > 8:
        return None
    extended = bool(identifier & CAN_EFF_FLAG)
    return CanFrame(identifier & (0x1FFFFFFF if extended else 0x7FF),
                    payload[:length], extended)


class SocketCanBackend(CanBackend):
    def __init__(self, interface="can0"):
        self.interface = interface
        self._lock = BusLock.for_bus(f"socketcan:{interface}")
        self._socket = None

    def connect(self):
        family = getattr(socket, "PF_CAN", getattr(socket, "AF_CAN", None))
        if family is None:
            raise TransportError("当前系统不支持 SocketCAN")
        self._lock.acquire()
        try:
            self._socket = socket.socket(family, socket.SOCK_RAW, socket.CAN_RAW)
            self._socket.bind((self.interface,))
            self._socket.setblocking(False)
        except OSError as exc:
            self.close()
            raise TransportError(f"无法打开 {self.interface}：{exc}") from exc

    def close(self):
        try:
            if self._socket is not None:
                self._socket.close()
                self._socket = None
        finally:
            self._lock.close()

    def _require_socket(self):
        if self._socket is None:
            raise TransportError("SocketCAN 尚未连接")
        return self._socket

    def send(self, frame):
        try:
            if self._require_socket().send(pack_frame(frame)) != CAN_FRAME.size:
                raise TransportError("SocketCAN 发送长度错误")
        except OSError as exc:
            raise TransportError(f"SocketCAN 发送失败：{exc}") from exc

    def recv(self, timeout_s):
        sock = self._require_socket()
        deadline = time.monotonic() + timeout_s
        try:
            while select.select([sock], [], [], max(0, deadline - time.monotonic()))[0]:
                data = sock.recv(CAN_FRAME.size)
                frame = unpack_frame(data) if len(data) == CAN_FRAME.size else None
                if frame is not None or time.monotonic() >= deadline:
                    return frame
        except BlockingIOError:
            return None
        except OSError as exc:
            raise TransportError(f"SocketCAN 接收失败：{exc}") from exc
        return None
