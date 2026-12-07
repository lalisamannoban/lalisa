from . import codes, rpc
from .codes import Command as C, Channel, channel_of
from .frames import decode_request

GRIP_RANGES = ((10, 1000), (150, 500), (1, 1080), (600, 2000), (0, 1),
               (0, 100), (1, 1), (1, 1), (1, 1), (0, 1))


def optional_range(value, lower, upper):
    return value == 0 or lower <= value <= upper


def motion_param_valid(channel, param_id, value):
    max_ramp = 10000 if channel == Channel.X else 2147483647
    if param_id == codes.MotionParam.DIRECTION:
        return value in (-1, 1)
    ranges = {1: (1, codes.MAX_AXIS_RPM[channel]), 2: (1, max_ramp), 3: (1, max_ramp),
              5: (1, 2147483647), 6: (0, 1), 7: (1, 2147483647), 8: (1, 2147483647)}
    low, high = ranges[param_id]
    return low <= value <= high


def validate_request(payload, *, admission_only=False):
    """Check firmware argument bounds independently of board state and axis travel."""
    try:
        command, fields = decode_request(payload, wire=True)
    except ValueError:
        return rpc.Result.BAD_COMMAND, "载荷或保留字节"
    channel = channel_of(command)
    checks = {}
    if channel <= Channel.Z:
        op = command & 7
        if "speed_rpm" in fields:
            checks["speed_rpm"] = fields["speed_rpm"] <= codes.MAX_AXIS_RPM[channel]
        if op == 0:
            checks["mode"] = fields["mode"] <= 1
        elif op in (1, 2) and fields["flags"] & ~codes.MOVE_ALLOW_SW_EXIT:
            if not checks["speed_rpm"]:
                return rpc.Result.RANGE, "speed_rpm"
            return rpc.Result.BAD_COMMAND, "flags"
        elif op in (5, 6):
            idx = fields["param_id"]
            if not admission_only:
                checks["param_id"] = 1 <= idx <= len(codes.MotionParam)
            if op == 5:
                checks["save_eeprom"] = fields["save_eeprom"] <= 1
                if not admission_only and checks["param_id"]:
                    checks["value"] = motion_param_valid(channel, idx, fields["value"])
        elif op == 7:
            checks["action"] = fields["action"] <= 2
    elif command == C.STOP and fields["ch_mask"] & ~codes.BUSY_MASK_ALL:
        return rpc.Result.BAD_COMMAND, "ch_mask"
    elif command == C.LED_SET:
        checks["mode"] = fields["mode"] <= 1
        checks["index"] = fields["index"] < codes.LED_COUNT
    elif command == C.GRIP_CLAMP:
        checks["distance_mm"] = fields["distance_mm"] <= 2000
        checks["speed_mm_s"] = optional_range(fields["speed_mm_s"], 10, 1000)
        checks["current_a"] = optional_range(fields["current_a"], 150, 500)
    elif command in (C.GRIP_ROTATE_ABS, C.GRIP_ROTATE_REL):
        checks["angle_deg"] = abs(fields["angle_deg"]) <= (
            36000000 if command == C.GRIP_ROTATE_ABS else 360000)
        checks["speed_dps"] = fields["speed_dps"] <= 1080
        checks["current_a"] = optional_range(fields["current_a"], 60, 200)
    elif command in (C.GRIP_SET_PARAM, C.GRIP_GET_PARAM):
        idx = fields["param_id"]
        checks["param_id"] = 1 <= idx <= len(GRIP_RANGES)
        if command == C.GRIP_SET_PARAM and checks["param_id"] and not admission_only:
            low, high = GRIP_RANGES[idx - 1]
            checks["value"] = low <= fields["value"] <= high
    for name, valid in checks.items():
        if not valid:
            return rpc.Result.RANGE, name
    return rpc.Result.OK, ""
