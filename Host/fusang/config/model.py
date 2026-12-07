from dataclasses import dataclass
from pathlib import Path
from typing import Mapping


@dataclass(frozen=True)
class AxisConfig:
    min_mm: float
    max_mm: float
    scale_num: int
    scale_den: int
    direction: int
    speed_rpm: int
    home_rpm: int
    switch_polarity: int


@dataclass(frozen=True)
class GripConfig:
    min_mm: float
    max_mm: float
    clamp_speed_min_mm_s: float
    clamp_speed_max_mm_s: float
    clamp_current_min_a: float
    clamp_current_max_a: float
    rotation_abs_max_deg: float
    rotation_rel_max_deg: float
    rotation_speed_max_dps: int
    rotation_current_min_a: float
    rotation_current_max_a: float


@dataclass(frozen=True)
class CanConfig:
    interface: str
    board: int
    bitrate: int
    device_type: int
    device_index: int
    channel: int
    dll_path: Path
    bridge_path: Path
    handshake_timeout_s: float
    reply_timeout_s: float
    motion_timeout_s: float
    retry_interval_s: float


@dataclass(frozen=True)
class DeviceConfig:
    axes: Mapping[str, AxisConfig]
    grip: GripConfig
    can: CanConfig
