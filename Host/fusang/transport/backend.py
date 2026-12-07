from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class CanFrame:
    arbitration_id: int
    data: bytes
    extended: bool = True

    def __post_init__(self):
        limit = 0x1FFFFFFF if self.extended else 0x7FF
        if not 0 <= self.arbitration_id <= limit:
            raise ValueError("CAN ID 超出帧类型的范围")
        if not isinstance(self.data, bytes) or len(self.data) > 8:
            raise ValueError("经典 CAN 帧的数据必须为 0..8 字节")


class CanBackend(ABC):
    @abstractmethod
    def connect(self):
        pass

    @abstractmethod
    def close(self):
        pass

    @abstractmethod
    def send(self, frame: CanFrame):
        pass

    @abstractmethod
    def recv(self, timeout_s: float) -> Optional[CanFrame]:
        pass
