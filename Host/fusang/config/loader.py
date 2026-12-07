import json
import math
import os
from dataclasses import fields
from pathlib import Path
from types import MappingProxyType

from ..domain.errors import ConfigError
from .defaults import CAN_TIMINGS, DEFAULT_CONFIG
from .model import AxisConfig, CanConfig, DeviceConfig, GripConfig


def _unique_fields(pairs):
    data = {}
    for key, value in pairs:
        if key in data:
            raise ValueError(f"重复字段 {key}")
        data[key] = value
    return data


def load_config(path=None):
    selected = Path(path if path is not None else os.environ.get(
        "FUSANG_DEVICE_CONFIG", DEFAULT_CONFIG)).expanduser().resolve()
    try:
        data = json.loads(selected.read_text(encoding="utf-8-sig"), object_pairs_hook=_unique_fields)
    except (OSError, ValueError) as exc:
        raise ConfigError(f"{selected}：{exc}", file=str(selected)) from exc

    def fail(key, message):
        raise ConfigError(f"{selected} {key}：{message}", file=str(selected), field=key)

    def shape(obj, keys, key):
        if not isinstance(obj, dict):
            fail(key, "必须为对象")
        for name in sorted(set(keys) - obj.keys()):
            fail(f"{key}.{name}", "缺少字段")
        for name in sorted(obj.keys() - set(keys)):
            fail(f"{key}.{name}", "未知字段")

    def read_model(obj, model, key):
        shape(obj, [field.name for field in fields(model)], key)
        values = {}
        for field in fields(model):
            name = field.name
            value = obj[name]
            location = f"{key}.{name}"
            if field.type in (Path, str):
                if not isinstance(value, str) or not value.strip() or "\x00" in value:
                    fail(location, "必须为非空字符串")
                values[name] = (selected.parent / value).resolve() if field.type is Path else value
                continue
            allowed = (int,) if field.type is int else (int, float)
            if type(value) not in allowed or abs(value) > 2**32 or not math.isfinite(value):
                fail(location, "必须为有限数值")
            values[name] = value
        return model(**values)

    shape(data, ("axes", "grip", "can"), "$")
    shape(data["axes"], ("x", "y", "z"), "$.axes")
    axes = {}
    for name, obj in data["axes"].items():
        key = f"$.axes.{name}"
        axis = read_model(obj, AxisConfig, key)
        ranges = {
            "min_mm": (0, 0), "max_mm": (0.001, 2147483.647),
            "scale_num": (1, 2147483647), "scale_den": (1, 2147483647),
            "speed_rpm": (1, 6000 if name == "x" else 10000),
            "home_rpm": (1, 6000 if name == "x" else 10000), "switch_polarity": (0, 1),
        }
        for prop, (low, high) in ranges.items():
            if not low <= getattr(axis, prop) <= high:
                fail(f"{key}.{prop}", f"允许范围 {low}..{high}")
        if axis.direction not in (-1, 1):
            fail(f"{key}.direction", "允许 -1 或 1")
        limit_units = int(axis.max_mm * 1000 + .5) * axis.scale_num // (1000 * axis.scale_den)
        if not 0 < limit_units <= (2147483648 if axis.direction < 0 else 2147483647):
            fail(f"{key}.max_mm", "该行程和换算比例产生的驱动计数超出范围")
        axes[name] = axis

    grip = read_model(data["grip"], GripConfig, "$.grip")
    for low_name, high_name, low, high in (
        ("min_mm", "max_mm", 0, 20),
        ("clamp_speed_min_mm_s", "clamp_speed_max_mm_s", 1, 100),
        ("clamp_current_min_a", "clamp_current_max_a", 0.15, 0.5),
        ("rotation_current_min_a", "rotation_current_max_a", 0.6, 2),
    ):
        minimum = getattr(grip, low_name)
        if not low <= minimum <= high:
            fail(f"$.grip.{low_name}", f"允许范围 {low}..{high}")
        if not minimum <= getattr(grip, high_name) <= high:
            fail(f"$.grip.{high_name}", f"允许范围 {minimum}..{high}")
    for name, high in (("rotation_speed_max_dps", 1080), ("rotation_abs_max_deg", 3600000),
                       ("rotation_rel_max_deg", 36000)):
        if not 0 < getattr(grip, name) <= high:
            fail(f"$.grip.{name}", f"必须大于 0 且不超过 {high}")

    can = read_model(data["can"], CanConfig, "$.can")
    if can.board not in (1, 2):
        fail("$.can.board", "允许总控 1 或分控 2")
    if can.bitrate not in CAN_TIMINGS:
        fail("$.can.bitrate", "不支持的 CAN 波特率")
    for name, low, high in (
        ("device_type", 1, 0xFFFFFFFF), ("device_index", 0, 0xFFFFFFFF), ("channel", 0, 1),
        ("retry_interval_s", 0.01, 1), ("handshake_timeout_s", 0.05, 120),
        ("reply_timeout_s", 0.05, 120), ("motion_timeout_s", 0.05, 600),
    ):
        if not low <= getattr(can, name) <= high:
            fail(f"$.can.{name}", f"允许范围 {low}..{high}")
    if can.motion_timeout_s < can.reply_timeout_s:
        fail("$.can.motion_timeout_s", "必须不小于 reply_timeout_s")
    return DeviceConfig(MappingProxyType(axes), grip, can)
