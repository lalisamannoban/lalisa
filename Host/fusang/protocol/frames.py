"""CAN RPC v2 payload layouts. Request fields use engineering units at the API."""
import struct
from decimal import Decimal, ROUND_HALF_UP

from ..domain.commands import CommandType
from . import codes, rpc
from .codes import Command as C, Channel, channel_of

# Field suffixes describe their units. Axis position, clamp position, speed and
# current conversions are shared by the request and completion codecs.
SCALES = {
    "target_mm": 1000, "delta_mm": 1000, "pos_mm": 1000, "distance_mm": 100,
    "speed_mm_s": 10, "angle_deg": 10, "speed_dps": 1,
}


def scaled(value, scale):
    if type(value) not in (int, float) or abs(value) > 2**53:
        raise ValueError("必须为有限数值")
    number = Decimal(str(value))
    if not number.is_finite():
        raise ValueError("必须为有限数值")
    return int((number * scale).to_integral_value(rounding=ROUND_HALF_UP))


_AXIS_REQUEST = (
    ("BH", "mode speed_rpm"), ("iHB", "target_mm speed_rpm flags"),
    ("iHB", "delta_mm speed_rpm flags"), ("", ""), ("", ""),
    ("BiB", "param_id value save_eeprom"), ("B", "param_id"), ("B", "action"),
)
_AXIS_REPLY = (
    ("iB", "pos_mm flags"), ("iB", "pos_mm flags"), ("iB", "pos_mm flags"),
    ("iB", "pos_mm flags"), ("iB", "pos_mm flags"),
    ("Bi", "param_id value"), ("Bi", "param_id value"), ("BB", "action drive_ok"),
)
_STATUS = "state fault busy_mask homed_mask sw_mask slave_online"
_REQUEST = {
    C.GRIP_CLAMP: ("HHHB", "distance_mm speed_mm_s current_a flags"),
    C.GRIP_ROTATE_ABS: ("iHB", "angle_deg speed_dps current_a"),
    C.GRIP_ROTATE_REL: ("iHB", "angle_deg speed_dps current_a"),
    C.GRIP_SET_PARAM: ("Bi", "param_id value"),
    C.GRIP_GET_PARAM: ("B", "param_id"),
    C.LED_SET: ("BBBBB", "mode r g b index"),
    C.STOP: ("B", "ch_mask"),
    C.FAULT_STOP: ("B", "reason"),
}
_REPLY = {
    C.STATUS: ("BBBBBB", _STATUS),
    C.VERSION: ("BBBBB", "major minor patch board version"),
    C.STOP: ("BB", "ch_mask state"),
    C.FAULT_STOP: ("BB", "reason state"),
    C.RECOVER: ("BB", "state fault"),
    C.LED_SET: ("BBBBB", "mode r g b index"),
    C.GRIP_INIT: ("B", "init_state"),
    C.GRIP_CLAMP: ("BH", "clamp_state distance_mm"),
    C.GRIP_ROTATE_ABS: ("Bi", "rotation_state angle_deg"),
    C.GRIP_ROTATE_REL: ("Bi", "rotation_state angle_deg"),
    C.GRIP_GET_ANGLE: ("Bi", "rotation_state angle_deg"),
    C.GRIP_GET_STATE: ("BBBH", "init_state clamp_state rotation_state distance_mm"),
    C.GRIP_SET_PARAM: ("Bi", "param_id value"),
    C.GRIP_GET_PARAM: ("Bi", "param_id value"),
}
OPTIONAL_REQUEST_FIELDS = {"speed_rpm", "speed_mm_s", "speed_dps", "current_a", "flags", "mode",
             "index", "save_eeprom", "ch_mask"}


def _layout(command, reply):
    if channel_of(command) <= Channel.Z:
        layout = (_AXIS_REPLY if reply else _AXIS_REQUEST)[command & 7]
    else:
        layout = (_REPLY if reply else _REQUEST).get(command, ("", ""))
    fmt, fields = layout
    return ">" + fmt, fields.split()


def request_fields(command):
    return tuple(_layout(C(command), False)[1])


def command_for(kind, axis=None):
    kind = CommandType(kind)
    if kind.name.startswith(("GRIP_", "LED_")):
        return C[kind.name]
    if axis not in codes.AXES:
        raise ValueError("axis 必须为 x、y 或 z")
    return C[f"{axis.upper()}_{kind.name}"]


def _scale(command, name):
    if name == "current_a":
        return 1000 if command == C.GRIP_CLAMP else 100
    return SCALES.get(name)


def _pack(command, reply, fields):
    fmt, names = _layout(command, reply)
    for name in fields:
        if name not in names:
            raise ValueError(f"{name}：未知字段")
    values = []
    for name in names:
        if name not in fields and (reply or name not in OPTIONAL_REQUEST_FIELDS):
            raise ValueError(f"{name}：缺少字段")
        value = fields.get(name, 0)
        scale = _scale(command, name)
        try:
            if scale is not None:
                raw = scaled(value, scale)
            elif isinstance(value, int) and not isinstance(value, bool):
                raw = value
            else:
                raise ValueError("必须为整数")
            struct.pack(">" + fmt[len(values) + 1], raw)
        except (ValueError, struct.error) as exc:
            raise ValueError(f"{name}：数值类型或字节范围错误") from exc
        values.append(raw)
    return struct.pack(fmt, *values)


def _unpack(command, reply, body, *, wire=False):
    fmt, names = _layout(command, reply)
    size = struct.calcsize(fmt)
    if any(body[size:]):
        raise ValueError("保留字节必须为零")
    values = struct.unpack_from(fmt, body)
    if wire:
        return dict(zip(names, values))
    fields = {}
    for name, value in zip(names, values):
        scale = _scale(command, name)
        fields[name] = value / scale if scale and scale != 1 else value
    return fields


def encode_request(command, **fields):
    command = C(command)
    return (bytes((command,)) + _pack(command, False, fields)).ljust(rpc.PAYLOAD_SIZE, b"\0")


def decode_request(payload, *, wire=False):
    if len(payload) != rpc.PAYLOAD_SIZE:
        raise ValueError("请求必须为 8 字节")
    command = C(payload[0])
    return command, _unpack(command, False, payload[1:], wire=wire)


def encode_completed(command, **fields):
    command = C(command)
    if command == C.HEARTBEAT:
        raise ValueError("心跳使用独立回复格式")
    return (bytes((rpc.COMPLETED, command)) + _pack(command, True, fields)).ljust(
        rpc.PAYLOAD_SIZE, b"\0")


def decode_completed(payload):
    if len(payload) != rpc.PAYLOAD_SIZE or payload[0] != rpc.COMPLETED:
        raise ValueError("无效 A1 回复")
    command = C(payload[1])
    if command == C.HEARTBEAT:
        raise ValueError("无效心跳阶段")
    fields = _unpack(command, True, payload[2:])
    if "state" in fields:
        fields["state_name"] = codes.BOARD_NAMES.get(fields["state"], "未知")
    if "flags" in fields:
        fields.update(homed=bool(fields["flags"] & codes.POS_HOMED),
                      switch=bool(fields["flags"] & codes.POS_SW),
                      drive_fault=bool(fields["flags"] & codes.POS_FAULT))
    return command, fields


def encode_heartbeat(values):
    return bytes((rpc.HEARTBEAT, *(values[key] for key in _STATUS.split()), 0))


def decode_heartbeat(payload):
    if len(payload) != rpc.PAYLOAD_SIZE or payload[0] != rpc.HEARTBEAT or payload[7]:
        raise ValueError("无效心跳回复")
    status = dict(zip(_STATUS.split(), payload[1:7]))
    status["state_name"] = codes.BOARD_NAMES.get(status["state"], "未知")
    return status
