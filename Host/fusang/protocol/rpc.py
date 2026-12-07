from enum import IntEnum
from typing import NamedTuple

VERSION = 2
HELLO_REQUEST = 0x700
HELLO_REPLY = 0x710
MARKER = 0x10000000
REPLY_BIT = 0x08000000
SEQUENCE_MASK = 0x7FFF
HEARTBEAT_S = 0.25
TIMEOUT_S = 2.0
RECOVERY_TIMEOUT_S = 8.0
CACHE_SIZE = 16
PAYLOAD_SIZE = 8


class Phase(IntEnum):
    ACCEPTED = 0xA0
    COMPLETED = 0xA1
    REJECTED = 0xA2
    FAILED = 0xA3
    PROGRESS = 0xA4
    HEARTBEAT = 0xF8


ACCEPTED, COMPLETED, REJECTED, FAILED, PROGRESS, HEARTBEAT = Phase


class Result(IntEnum):
    OK = 0
    BUSY = 1
    NOT_READY = 2
    RANGE = 3
    FAULT_LOCKED = 4
    BAD_COMMAND = 5
    STALE = 6
    CANCELLED = 7
    TIMEOUT = 8
    DRIVE_ERROR = 9
    LIMIT_HIT = 10


RESULTS = {
    Result.OK: "成功", Result.BUSY: "目标通道忙", Result.NOT_READY: "设备未就绪",
    Result.RANGE: "目标或参数越界", Result.FAULT_LOCKED: "停止或故障已锁存",
    Result.BAD_COMMAND: "命令或参数格式错误", Result.STALE: "会话或序号失效",
    Result.CANCELLED: "动作已取消", Result.TIMEOUT: "等待超时",
    Result.DRIVE_ERROR: "驱动器或夹爪异常", Result.LIMIT_HIT: "触发原点或限位保护",
}


class Identifier(NamedTuple):
    board: int
    generation: int
    sequence: int
    reply: bool


def encode_id(board, generation, sequence, reply=False):
    if not (0 <= board <= 0xF and 0 <= generation <= 255 and 0 <= sequence <= SEQUENCE_MASK):
        raise ValueError("CAN RPC ID 字段越界")
    return MARKER | (REPLY_BIT if reply else 0) | (sequence << 12) | (generation << 4) | board


def decode_id(identifier, reply=None):
    if not 0 <= identifier <= 0x1FFFFFFF or not identifier & MARKER:
        raise ValueError("无效 CAN RPC ID")
    fields = Identifier(identifier & 0xF, (identifier >> 4) & 0xFF,
                        (identifier >> 12) & SEQUENCE_MASK, bool(identifier & REPLY_BIT))
    if reply is not None and fields.reply != reply:
        raise ValueError("CAN RPC ID 方向不匹配")
    return fields


def hello_request(nonce):
    return nonce.to_bytes(4, "big") + bytes((VERSION, 0, 0, 0))


def hello_reply(nonce, generation, state, fault):
    return nonce.to_bytes(4, "big") + bytes((generation, state, fault, VERSION))


def decode_hello_reply(payload):
    if len(payload) != PAYLOAD_SIZE or payload[7] != VERSION:
        raise ValueError("无效 HELLO 回复")
    return (int.from_bytes(payload[:4], "big"), *payload[4:7])


def result_frame(command, phase, result, state, fault):
    return bytes((phase, command, result, state, fault, 0, 0, 0))
