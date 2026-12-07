from enum import IntEnum

BOARD_MASTER = 1
BOARD_SLAVE = 2
FW_VERSION = (5, 0, 0)
MOTION_CHANNELS = 4


class Channel(IntEnum):
    X = 0
    Y = 1
    Z = 2
    GRIP = 3
    CONTROL = 4
    INVALID = 5


class Command(IntEnum):
    X_HOME = 0x10
    X_MOVE_ABS = 0x11
    X_MOVE_REL = 0x12
    X_SET_ZERO = 0x13
    X_GET_POS = 0x14
    X_SET_MOTION = 0x15
    X_GET_MOTION = 0x16
    X_ENABLE = 0x17
    Y_HOME = 0x20
    Y_MOVE_ABS = 0x21
    Y_MOVE_REL = 0x22
    Y_SET_ZERO = 0x23
    Y_GET_POS = 0x24
    Y_SET_MOTION = 0x25
    Y_GET_MOTION = 0x26
    Y_ENABLE = 0x27
    Z_HOME = 0x30
    Z_MOVE_ABS = 0x31
    Z_MOVE_REL = 0x32
    Z_SET_ZERO = 0x33
    Z_GET_POS = 0x34
    Z_SET_MOTION = 0x35
    Z_GET_MOTION = 0x36
    Z_ENABLE = 0x37
    GRIP_INIT = 0x40
    GRIP_CLAMP = 0x41
    GRIP_ROTATE_ABS = 0x42
    GRIP_ROTATE_REL = 0x43
    GRIP_GET_STATE = 0x44
    GRIP_GET_ANGLE = 0x45
    GRIP_SET_PARAM = 0x46
    GRIP_GET_PARAM = 0x47
    LED_SET = 0x60
    RELEASE = 0xE6
    FAULT_STOP = 0xE7
    RECOVER = 0xE9
    STOP = 0xF2
    VERSION = 0xF4
    HEARTBEAT = 0xF8
    STATUS = 0xFA


class MotionParam(IntEnum):
    SPEED_RPM = 1
    ACCEL = 2
    DECEL = 3
    DIRECTION = 4
    MAX_TRAVEL_UM = 5
    SW_POLARITY = 6
    SCALE_NUM = 7
    SCALE_DEN = 8


class GripParam(IntEnum):
    CLAMP_SPEED = 1
    CLAMP_CURRENT = 2
    ROT_SPEED = 3
    ROT_CURRENT = 4
    STALL_STOP_EN = 5
    STALL_SENS = 6
    RESET_MULTITURN = 7
    SAVE = 8
    RESTORE = 9
    MOTOR_ENABLE = 10


class BoardState(IntEnum):
    READY = 0
    BUSY = 1
    STOPPING = 2
    STOPPED = 3
    FAULT = 4


BOARD_NAMES = {
    BoardState.READY: "就绪", BoardState.BUSY: "执行中", BoardState.STOPPING: "停止中",
    BoardState.STOPPED: "已停止", BoardState.FAULT: "故障锁存",
}
AXES = ("x", "y", "z")
MASK_X = 1 << Channel.X
MASK_Y = 1 << Channel.Y
MASK_Z = 1 << Channel.Z
MASK_GRIP = 1 << Channel.GRIP
SW_MASK_ALL = MASK_X | MASK_Y | MASK_Z
SLAVE_MASK = MASK_Y | MASK_Z | MASK_GRIP
BUSY_MASK_ALL = SW_MASK_ALL | MASK_GRIP
HOMED_MASK_ALL = BUSY_MASK_ALL
MOVE_ALLOW_SW_EXIT = 0x01
POS_HOMED = 0x01
POS_SW = 0x02
POS_FAULT = 0x04
LED_MAX_COMPONENT = 85
LED_COUNT = 22
MAX_AXIS_RPM = (6000, 10000, 10000)


def channel_of(command):
    if Command.X_HOME <= command <= Command.GRIP_GET_PARAM and not command & 0x08:
        return Channel((command >> 4) - 1)
    return Channel.CONTROL if command in CONTROL_COMMANDS else Channel.INVALID


CONTROL_COMMANDS = frozenset(command for command in Command if command >= Command.LED_SET)
POSITION_QUERIES = (Command.X_GET_POS, Command.Y_GET_POS, Command.Z_GET_POS)
