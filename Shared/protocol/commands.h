#ifndef FUSANG_COMMANDS_H
#define FUSANG_COMMANDS_H

#include <stdbool.h>
#include <stdint.h>

#define RPC_BOARD_MASTER 1U
#define RPC_BOARD_SLAVE 2U
#define FW_VERSION_MAJOR 5U
#define FW_VERSION_MINOR 0U
#define FW_VERSION_PATCH 0U

typedef enum {
    RPC_CH_X = 0,
    RPC_CH_Y = 1,
    RPC_CH_Z = 2,
    RPC_CH_GRIP = 3,
    RPC_CH_CONTROL = 4,
    RPC_MOTION_CHANNELS = 4,
    RPC_CH_INVALID = 5
} RpcChannel;

typedef enum {
    CMD_X_HOME = 0x10,
    CMD_X_MOVE_ABS = 0x11,
    CMD_X_MOVE_REL = 0x12,
    CMD_X_SET_ZERO = 0x13,
    CMD_X_GET_POS = 0x14,
    CMD_X_SET_MOTION = 0x15,
    CMD_X_GET_MOTION = 0x16,
    CMD_X_ENABLE = 0x17,
    CMD_Y_HOME = 0x20,
    CMD_Y_MOVE_ABS = 0x21,
    CMD_Y_MOVE_REL = 0x22,
    CMD_Y_SET_ZERO = 0x23,
    CMD_Y_GET_POS = 0x24,
    CMD_Y_SET_MOTION = 0x25,
    CMD_Y_GET_MOTION = 0x26,
    CMD_Y_ENABLE = 0x27,
    CMD_Z_HOME = 0x30,
    CMD_Z_MOVE_ABS = 0x31,
    CMD_Z_MOVE_REL = 0x32,
    CMD_Z_SET_ZERO = 0x33,
    CMD_Z_GET_POS = 0x34,
    CMD_Z_SET_MOTION = 0x35,
    CMD_Z_GET_MOTION = 0x36,
    CMD_Z_ENABLE = 0x37,
    CMD_GRIP_INIT = 0x40,
    CMD_GRIP_CLAMP = 0x41,
    CMD_GRIP_ROTATE_ABS = 0x42,
    CMD_GRIP_ROTATE_REL = 0x43,
    CMD_GRIP_GET_STATE = 0x44,
    CMD_GRIP_GET_ANGLE = 0x45,
    CMD_GRIP_SET_PARAM = 0x46,
    CMD_GRIP_GET_PARAM = 0x47,
    CMD_LED_SET = 0x60,
    CMD_RELEASE = 0xE6,
    CMD_FAULT_STOP = 0xE7,
    CMD_RECOVER = 0xE9,
    CMD_STOP = 0xF2,
    CMD_VERSION = 0xF4,
    CMD_HEARTBEAT = 0xF8,
    CMD_STATUS = 0xFA
} RpcCommand;

typedef enum {
    MOTION_PARAM_SPEED_RPM = 1,
    MOTION_PARAM_ACCEL = 2,
    MOTION_PARAM_DECEL = 3,
    MOTION_PARAM_DIRECTION = 4,
    MOTION_PARAM_MAX_TRAVEL_UM = 5,
    MOTION_PARAM_SW_POLARITY = 6,
    MOTION_PARAM_SCALE_NUM = 7,
    MOTION_PARAM_SCALE_DEN = 8
} MotionParamId;

typedef enum {
    GRIP_PARAM_CLAMP_SPEED = 1,
    GRIP_PARAM_CLAMP_CURRENT = 2,
    GRIP_PARAM_ROT_SPEED = 3,
    GRIP_PARAM_ROT_CURRENT = 4,
    GRIP_PARAM_STALL_STOP_EN = 5,
    GRIP_PARAM_STALL_SENS = 6,
    GRIP_PARAM_RESET_MULTITURN = 7,
    GRIP_PARAM_SAVE = 8,
    GRIP_PARAM_RESTORE = 9,
    GRIP_PARAM_MOTOR_ENABLE = 10
} GripParamId;

#define RPC_MASK_X (1U << RPC_CH_X)
#define RPC_MASK_Y (1U << RPC_CH_Y)
#define RPC_MASK_Z (1U << RPC_CH_Z)
#define RPC_MASK_GRIP (1U << RPC_CH_GRIP)
#define RPC_BUSY_MASK_ALL (RPC_MASK_X | RPC_MASK_Y | RPC_MASK_Z | RPC_MASK_GRIP)
#define RPC_HOMED_MASK_ALL RPC_BUSY_MASK_ALL
#define RPC_SW_MASK_ALL (RPC_MASK_X | RPC_MASK_Y | RPC_MASK_Z)
#define RPC_SLAVE_MASK (RPC_MASK_Y | RPC_MASK_Z | RPC_MASK_GRIP)
#define CMD_MOVE_ALLOW_SW_EXIT 0x01U
#define CMD_POS_HOMED 0x01U
#define CMD_POS_SW 0x02U
#define CMD_POS_FAULT 0x04U
#define CMD_LED_MAX_COMPONENT 85U
#define CMD_LED_COUNT 22U

static inline bool Cmd_IsMotionChannel(RpcChannel channel)
{
    return (unsigned)channel < RPC_MOTION_CHANNELS;
}

static inline RpcChannel Cmd_ChannelOf(uint8_t cmd)
{
    if (cmd >= CMD_X_HOME && cmd <= CMD_GRIP_GET_PARAM && (cmd & 0x08U) == 0U)
        return (RpcChannel)((cmd >> 4) - 1U);

    switch (cmd) {
    case CMD_HEARTBEAT:
    case CMD_STATUS:
    case CMD_STOP:
    case CMD_FAULT_STOP:
    case CMD_RECOVER:
    case CMD_RELEASE:
    case CMD_VERSION:
    case CMD_LED_SET:
        return RPC_CH_CONTROL;
    default:
        return RPC_CH_INVALID;
    }
}

static inline bool Cmd_IsControl(uint8_t cmd)
{
    return Cmd_ChannelOf(cmd) == RPC_CH_CONTROL;
}

static inline bool Cmd_IsSlaveCommand(uint8_t cmd)
{
    RpcChannel channel = Cmd_ChannelOf(cmd);
    return channel >= RPC_CH_Y && channel <= RPC_CH_GRIP;
}

static inline bool Cmd_IsValid(uint8_t cmd)
{
    return Cmd_ChannelOf(cmd) != RPC_CH_INVALID;
}

static inline bool Cmd_IsStop(uint8_t cmd)
{
    return cmd == CMD_STOP || cmd == CMD_FAULT_STOP;
}

static inline uint16_t Cmd_ReadBe16(const uint8_t *data)
{
    return (uint16_t)(((uint16_t)data[0] << 8) | data[1]);
}

static inline uint32_t Cmd_ReadBe32(const uint8_t *data)
{
    return ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
           ((uint32_t)data[2] << 8) | (uint32_t)data[3];
}

static inline int32_t Cmd_ReadBeI32(const uint8_t *data)
{
    uint32_t value = Cmd_ReadBe32(data);
    if (value <= INT32_MAX) return (int32_t)value;
    return -1 - (int32_t)(UINT32_MAX - value);
}

static inline void Cmd_WriteBe16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value >> 8);
    data[1] = (uint8_t)value;
}

static inline void Cmd_WriteBe32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value >> 24);
    data[1] = (uint8_t)(value >> 16);
    data[2] = (uint8_t)(value >> 8);
    data[3] = (uint8_t)value;
}

#endif
