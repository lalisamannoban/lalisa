"""In-process CAN bus. The protocol supplies the simulated device model."""
from collections import deque
from threading import Condition
from time import monotonic

from ..domain.errors import TransportError
from .backend import CanBackend


class SimulatorBackend(CanBackend):
    def __init__(self, model):
        self.model = model
        self._condition = Condition()
        self._frames = deque()
        self._connected = False

    def inject(self, command, **options):
        with self._condition:
            self.model.inject(command, **options)

    def connect(self):
        with self._condition:
            self._connected = True

    def close(self):
        with self._condition:
            self._connected = False
            self._frames.clear()
            self._condition.notify_all()

    def send(self, frame):
        with self._condition:
            if not self._connected:
                raise TransportError("仿真 CAN 总线尚未连接")
            now = monotonic()
            self._frames.extend(self.model.tick(now))
            self._frames.extend(self.model.receive(frame, now))
            self._condition.notify_all()

    def recv(self, timeout_s):
        with self._condition:
            deadline = monotonic() + timeout_s
            while self._connected:
                now = monotonic()
                self._frames.extend(self.model.tick(now))
                if self._frames:
                    return self._frames.popleft()
                remaining = deadline - now
                if remaining <= 0:
                    break
                wakeup = self.model.next_wakeup()
                delay = remaining if wakeup is None else max(0, wakeup - now)
                self._condition.wait(min(remaining, delay))
            return None
