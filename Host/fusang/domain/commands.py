from dataclasses import dataclass
from enum import Enum
from typing import Tuple, Union


class CommandType(str, Enum):
    HOME = "home"
    MOVE_ABS = "move_abs"
    MOVE_REL = "move_rel"
    SET_ZERO = "set_zero"
    GET_POS = "get_pos"
    SET_MOTION = "set_motion"
    GET_MOTION = "get_motion"
    ENABLE = "enable"
    GRIP_INIT = "grip_init"
    GRIP_CLAMP = "grip_clamp"
    GRIP_ROTATE_ABS = "grip_rotate_abs"
    GRIP_ROTATE_REL = "grip_rotate_rel"
    GRIP_GET_STATE = "grip_get_state"
    GRIP_GET_ANGLE = "grip_get_angle"
    GRIP_SET_PARAM = "grip_set_param"
    GRIP_GET_PARAM = "grip_get_param"
    LED_SET = "led_set"


@dataclass(frozen=True)
class ActionStep:
    id: str
    title: str
    type: CommandType
    channel: int
    frame: bytes


@dataclass(frozen=True)
class ParallelStep:
    id: str
    title: str
    actions: Tuple[ActionStep, ...]


@dataclass(frozen=True)
class WaitStep:
    id: str
    title: str
    seconds: float


@dataclass(frozen=True)
class CompiledPlan:
    id: str
    title: str
    steps: Tuple[Union[ActionStep, ParallelStep, WaitStep], ...]
    digest: str
