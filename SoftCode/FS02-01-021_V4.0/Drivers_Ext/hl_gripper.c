#include "hl_gripper.h"
#include "rs485_slave.h"
#include "cmsis_os2.h"
#include <string.h>

#define GRIP_NODE 1U
#define GRIP_IO_TIMEOUT_MS 30U
#define GRIP_ACTION_TIMEOUT_MS 45000U
#define GRIP_START_MS 50U

#define REG_INIT 0x0000U
#define REG_CLAMP_POSITION 0x0002U
#define REG_ROT_ABS 0x000AU
#define REG_ROT_REL 0x0014U
#define REG_ENABLE 0x0016U
#define REG_INIT_STATE 0x0040U
#define REG_CLAMP_STATE 0x0041U
#define REG_CLAMP_ACTUAL 0x0042U
#define REG_ROT_STATE 0x0048U
#define REG_ROT_ACTUAL 0x004AU
#define INIT_COMPLETE 5U

typedef struct {
    uint16_t reg;
    uint16_t scale; /* RPC units per device unit for float registers. */
    uint16_t min, max;
    bool trigger;
} GripParameter;

static const GripParameter parameters[] = {
    {0x0004U, 10U, 10U, 1000U, false},
    {0x0006U, 1000U, 150U, 500U, false},
    {0x000EU, 1U, 1U, 1080U, false},
    {0x0010U, 1000U, 600U, 2000U, false},
    {0x009EU, 0U, 0U, 1U, false},
    {0x009FU, 0U, 0U, 100U, false},
    {0x008FU, 0U, 1U, 1U, true},
    {0x0084U, 0U, 1U, 1U, true},
    {0x0085U, 0U, 1U, 1U, true},
    {REG_ENABLE, 0U, 0U, 1U, false}
};

static volatile bool initialized;
static bool stop_unconfirmed;

static RpcResult read16(uint16_t reg, uint16_t *value)
{
    return Rs485Slave_ReadRegs(GRIP_NODE, reg, 1U, value, GRIP_IO_TIMEOUT_MS);
}

static RpcResult write16(uint16_t reg, uint16_t value)
{
    return Rs485Slave_WriteReg(GRIP_NODE, reg, value, GRIP_IO_TIMEOUT_MS);
}

static RpcResult write_float(uint16_t reg, float value, bool retry)
{
    uint32_t bits;
    uint16_t words[2];
    memcpy(&bits, &value, sizeof(bits));
    words[0] = (uint16_t)(bits >> 16);
    words[1] = (uint16_t)bits;
    return retry ? Rs485Slave_WriteRegs(GRIP_NODE, reg, words, 2U, GRIP_IO_TIMEOUT_MS) :
                   ModbusRtu_WriteRegs(GRIP_NODE, reg, words, 2U, GRIP_IO_TIMEOUT_MS, false);
}

static RpcResult read_scaled(uint16_t reg, uint16_t scale, int32_t *value)
{
    uint16_t words[2];
    uint32_t bits;
    float raw;
    double rounded;
    RpcResult result = Rs485Slave_ReadRegs(GRIP_NODE, reg, 2U, words, GRIP_IO_TIMEOUT_MS);
    if (result != RPC_OK) return result;
    bits = ((uint32_t)words[0] << 16) | words[1];
    if ((bits & 0x7F800000UL) == 0x7F800000UL) return RPC_DRIVE_ERROR;
    memcpy(&raw, &bits, sizeof(raw));
    rounded = (double)raw * scale;
    rounded += rounded < 0.0 ? -0.5 : 0.5;
    if (rounded <= (double)INT32_MIN - 1.0 || rounded >= (double)INT32_MAX + 1.0)
        return RPC_DRIVE_ERROR;
    *value = (int32_t)rounded;
    return RPC_OK;
}

static RpcResult read_init(uint16_t *state)
{
    RpcResult result = read16(REG_INIT_STATE, state);
    if (result == RPC_OK) initialized = *state == INIT_COMPLETE;
    return result;
}

void HlGripper_Start(void)
{
    uint16_t state;
    (void)read_init(&state);
}

bool HlGripper_Initialized(void)
{
    return initialized;
}

void HlGripper_Abort(void)
{
    ModbusRtu_Cancel();
}

RpcResult HlGripper_Halt(void)
{
    RpcResult result = write16(REG_ENABLE, 0U);
    stop_unconfirmed = result != RPC_OK;
    return result;
}

RpcResult HlGripper_Recover(void)
{
    uint16_t enabled;
    RpcResult result = HlGripper_Halt();
    if (result == RPC_OK) result = write16(REG_ENABLE, 1U);
    if (result == RPC_OK) result = read16(REG_ENABLE, &enabled);
    if (result == RPC_OK && enabled != 1U) result = RPC_DRIVE_ERROR;
    return result;
}

static RpcResult write_parameter(uint8_t id, int32_t value)
{
    const GripParameter *param = &parameters[id - 1U];
    if (value < param->min || value > param->max) return RPC_RANGE;
    if (param->scale != 0U) return write_float(param->reg, (float)value / param->scale, true);
    if (param->trigger)
        return ModbusRtu_WriteReg(GRIP_NODE, param->reg, (uint16_t)value, GRIP_IO_TIMEOUT_MS, false);
    return write16(param->reg, (uint16_t)value);
}

static RpcResult parameter_command(const uint8_t *request, uint8_t *reply)
{
    const GripParameter *param = &parameters[request[1] - 1U];
    int32_t value;
    uint16_t raw;
    RpcResult result;
    if (request[0] == CMD_GRIP_SET_PARAM) {
        value = Cmd_ReadBeI32(&request[2]);
        result = write_parameter(request[1], value);
        if (result == RPC_OK && request[1] == GRIP_PARAM_RESTORE) initialized = false;
    } else if (param->scale != 0U) {
        result = read_scaled(param->reg, param->scale, &value);
    } else {
        result = read16(param->reg, &raw);
        if (result == RPC_OK) value = raw;
    }

    if (result == RPC_OK) {
        reply[2] = request[1];
        Cmd_WriteBe32(&reply[3], (uint32_t)value);
    }
    return result;
}

static RpcResult ready(void)
{
    uint16_t state, enabled;
    RpcResult result = read_init(&state);
    if (result != RPC_OK) return result;
    if (state != INIT_COMPLETE) return RPC_NOT_READY;
    result = read16(REG_ENABLE, &enabled);
    if (result != RPC_OK) return result;
    return enabled == 1U ? RPC_OK : RPC_NOT_READY;
}

static RpcResult wait_action(uint8_t command, uint16_t *state)
{
    uint32_t start = HAL_GetTick();
    uint16_t reg = command == CMD_GRIP_CLAMP ? REG_CLAMP_STATE : REG_ROT_STATE;
    while (HAL_GetTick() - start < GRIP_START_MS) {
        if (ModbusRtu_Cancelled()) return RPC_CANCELLED;
        osDelay(1U);
    }
    do {
        RpcResult result = command == CMD_GRIP_INIT ? read_init(state) : read16(reg, state);
        if (result != RPC_OK) return result;
        if (command == CMD_GRIP_INIT) {
            if (*state == INIT_COMPLETE) return RPC_OK;
        } else {
            if (*state == 0U || *state == (command == CMD_GRIP_CLAMP ? 2U : 4U)) return RPC_OK;
            if (*state == 3U || *state > 4U) return RPC_DRIVE_ERROR;
        }
        osDelay(5U);
    } while (HAL_GetTick() - start < GRIP_ACTION_TIMEOUT_MS);
    return RPC_TIMEOUT;
}

static RpcResult clamp_position(uint8_t *data)
{
    int32_t position;
    RpcResult result = read_scaled(REG_CLAMP_ACTUAL, 100U, &position);
    if (result != RPC_OK) return result;
    if (position < 0 || position > UINT16_MAX) return RPC_DRIVE_ERROR;
    Cmd_WriteBe16(data, (uint16_t)position);
    return RPC_OK;
}

static RpcResult angle_reply(uint8_t *reply, uint16_t state)
{
    int32_t angle;
    RpcResult result = read_scaled(REG_ROT_ACTUAL, 10U, &angle);
    if (result == RPC_OK) {
        reply[2] = (uint8_t)state;
        Cmd_WriteBe32(&reply[3], (uint32_t)angle);
    }
    return result;
}

static RpcResult execute_action(const uint8_t *request, uint8_t *reply)
{
    uint8_t command = request[0];
    uint16_t state, speed, current;
    RpcResult result;

    if (command == CMD_GRIP_INIT) {
        result = read16(REG_ENABLE, &state);
        if (result != RPC_OK) return result;
        if (state != 1U) return RPC_NOT_READY;
        initialized = false;
        result = ModbusRtu_WriteReg(GRIP_NODE, REG_INIT, 1U, GRIP_IO_TIMEOUT_MS, false);
    } else {
        result = ready();
        if (result != RPC_OK) return result;
        if (command == CMD_GRIP_CLAMP) {
            speed = Cmd_ReadBe16(&request[3]);
            current = Cmd_ReadBe16(&request[5]);
            if (speed != 0U) result = write_parameter(GRIP_PARAM_CLAMP_SPEED, speed);
            if (result == RPC_OK && current != 0U)
                result = write_parameter(GRIP_PARAM_CLAMP_CURRENT, current);
            if (result != RPC_OK) return result;
            result = write_float(REG_CLAMP_POSITION, (float)Cmd_ReadBe16(&request[1]) / 100.0f, false);
        } else {
            speed = Cmd_ReadBe16(&request[5]);
            current = (uint16_t)request[7] * 10U;
            if (speed != 0U) result = write_parameter(GRIP_PARAM_ROT_SPEED, speed);
            if (result == RPC_OK && current != 0U)
                result = write_parameter(GRIP_PARAM_ROT_CURRENT, current);
            if (result != RPC_OK) return result;
            result = write_float(command == CMD_GRIP_ROTATE_ABS ? REG_ROT_ABS : REG_ROT_REL,
                                 (float)Cmd_ReadBeI32(&request[1]) / 10.0f, false);
        }
    }

    if (result == RPC_OK) result = wait_action(command, &state);
    if (result != RPC_OK) {
        /* Writes that trigger motion are sent once. An ambiguous reply is
           handled by stopping, so a relative rotate can never be replayed. */
        if (result != RPC_CANCELLED) (void)HlGripper_Halt();
        return result;
    }
    reply[2] = (uint8_t)state;
    if (command == CMD_GRIP_CLAMP) return clamp_position(&reply[3]);
    if (command == CMD_GRIP_INIT) return RPC_OK;
    return angle_reply(reply, state);
}

static bool optional_range(uint16_t value, uint16_t min, uint16_t max)
{
    return value == 0U || (value >= min && value <= max);
}

RpcResult HlGripper_CheckRequest(const uint8_t *request)
{
    unsigned used = 1U;
    switch (request[0]) {
    case CMD_GRIP_CLAMP:
        return Cmd_ReadBe16(&request[1]) <= 2000U &&
               optional_range(Cmd_ReadBe16(&request[3]), 10U, 1000U) &&
               optional_range(Cmd_ReadBe16(&request[5]), 150U, 500U) ? RPC_OK : RPC_RANGE;
    case CMD_GRIP_ROTATE_ABS:
    case CMD_GRIP_ROTATE_REL: {
        int32_t angle = Cmd_ReadBeI32(&request[1]);
        int32_t limit = request[0] == CMD_GRIP_ROTATE_ABS ? 36000000 : 360000;
        return angle >= -limit && angle <= limit && Cmd_ReadBe16(&request[5]) <= 1080U &&
               optional_range(request[7], 60U, 200U) ? RPC_OK : RPC_RANGE;
    }
    case CMD_GRIP_SET_PARAM:
    case CMD_GRIP_GET_PARAM:
        used = request[0] == CMD_GRIP_SET_PARAM ? 6U : 2U;
        break;
    default:
        break;
    }
    for (; used < RPC_PAYLOAD_SIZE; ++used) {
        if (request[used] != 0U) return RPC_BAD_COMMAND;
    }
    if ((request[0] == CMD_GRIP_SET_PARAM || request[0] == CMD_GRIP_GET_PARAM) &&
        (request[1] == 0U || request[1] > GRIP_PARAM_MOTOR_ENABLE)) return RPC_RANGE;
    return RPC_OK;
}

RpcResult HlGripper_Execute(const uint8_t *request, uint8_t *reply)
{
    uint16_t state, grip;
    RpcResult result;

    switch (request[0]) {
    case CMD_GRIP_GET_STATE:
        result = read_init(&state);
        if (result != RPC_OK) return result;
        reply[2] = (uint8_t)state;
        result = read16(REG_CLAMP_STATE, &grip);
        if (result != RPC_OK) return result;
        result = read16(REG_ROT_STATE, &state);
        if (result != RPC_OK) return result;
        reply[3] = (uint8_t)grip;
        reply[4] = (uint8_t)state;
        return clamp_position(&reply[5]);
    case CMD_GRIP_GET_ANGLE:
        result = read16(REG_ROT_STATE, &state);
        return result == RPC_OK ? angle_reply(reply, state) : result;
    case CMD_GRIP_GET_PARAM:
        return parameter_command(request, reply);
    default:
        if (stop_unconfirmed) return RPC_FAULT_LOCKED;
        if (request[0] == CMD_GRIP_SET_PARAM) return parameter_command(request, reply);
        return execute_action(request, reply);
    }
}
