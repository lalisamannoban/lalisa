#include "motion_axis.h"
#include "eeprom_io.h"
#include "modbus_rtu.h"
#include <string.h>

#define PARAM_VERSION 1U
#define PARAM_SLOT_SIZE 64U
#define PARAM_DATA_OFFSET 10U
#define PARAM_CRC_OFFSET (PARAM_DATA_OFFSET + 4U * MOTION_PARAM_COUNT)
#define PARAM_RECORD_SIZE (PARAM_CRC_OFFSET + 2U)

bool MotionAxis_Units(const MotionParams *params, int32_t um, int32_t *units)
{
    int64_t value = (int64_t)um * params->value[MOTION_PARAM_SCALE_NUM - 1U] *
                    params->value[MOTION_PARAM_DIRECTION - 1U];
    value /= (int64_t)1000 * params->value[MOTION_PARAM_SCALE_DEN - 1U];
    if (value < INT32_MIN || value > INT32_MAX) return false;
    *units = (int32_t)value;
    return true;
}

bool MotionAxis_Micrometres(const MotionParams *params, int32_t units, int32_t *um)
{
    int64_t signed_units = (int64_t)units * params->value[MOTION_PARAM_DIRECTION - 1U];
    uint64_t magnitude = (uint64_t)(signed_units < 0 ? -signed_units : signed_units);
    uint64_t scale = (uint64_t)1000 * params->value[MOTION_PARAM_SCALE_DEN - 1U];
    uint64_t divisor = (uint64_t)params->value[MOTION_PARAM_SCALE_NUM - 1U];
    uint64_t limit = INT32_MAX + (uint64_t)(signed_units < 0);
    int64_t result;

    if (magnitude > ((limit + 1U) * divisor - 1U) / scale) return false;
    result = (int64_t)(magnitude * scale / divisor);
    *um = (int32_t)(signed_units < 0 ? -result : result);
    return true;
}

RpcResult MotionAxis_Target(const MotionParams *params, bool homed, bool relative,
                            int32_t requested_um, int32_t current_units, int32_t *target_units)
{
    int32_t requested_units, max_units;
    int32_t max_um = params->value[MOTION_PARAM_MAX_TRAVEL_UM - 1U];
    int32_t direction = params->value[MOTION_PARAM_DIRECTION - 1U];
    int64_t target;

    if (!relative && !homed) return RPC_NOT_READY;
    if (!relative && (requested_um < 0 || requested_um > max_um)) return RPC_RANGE;
    if (!MotionAxis_Units(params, requested_um, &requested_units)) return RPC_RANGE;
    target = requested_units + (relative ? (int64_t)current_units : 0);
    if (target < INT32_MIN || target > INT32_MAX) return RPC_RANGE;
    if (relative && homed) {
        int32_t current_um;
        int64_t end_um;
        if (!MotionAxis_Micrometres(params, current_units, &current_um) ||
            !MotionAxis_Units(params, max_um, &max_units)) return RPC_RANGE;
        end_um = (int64_t)current_um + requested_um;
        if (end_um < 0 || end_um > max_um || target * direction < 0 ||
            target * direction > (int64_t)max_units * direction) return RPC_RANGE;
    }
    *target_units = (int32_t)target;
    return RPC_OK;
}

static bool valid_params(const MotionParams *params, uint16_t max_rpm, int32_t max_ramp)
{
    const int32_t *p = params->value;
    int32_t max_units;
    return p[0] > 0 && p[0] <= max_rpm && p[1] > 0 && p[1] <= max_ramp &&
           p[2] > 0 && p[2] <= max_ramp && (p[3] == -1 || p[3] == 1) &&
           p[4] > 0 && (p[5] == 0 || p[5] == 1) && p[6] > 0 && p[7] > 0 &&
           MotionAxis_Units(params, p[4], &max_units) && max_units != 0;
}

static bool read_slot(uint16_t address, uint32_t magic, uint16_t max_rpm, int32_t max_ramp,
                      MotionParams *params, uint32_t *generation)
{
    uint8_t raw[PARAM_RECORD_SIZE];
    unsigned i;
    if (!M24C64_Read(address, raw, sizeof(raw)) || Cmd_ReadBe32(raw) != magic ||
        Cmd_ReadBe16(&raw[4]) != PARAM_VERSION ||
        Cmd_ReadBe16(&raw[PARAM_CRC_OFFSET]) != ModbusRtu_Crc16(raw, PARAM_CRC_OFFSET))
        return false;
    for (i = 0U; i < MOTION_PARAM_COUNT; ++i)
        params->value[i] = Cmd_ReadBeI32(&raw[PARAM_DATA_OFFSET + 4U * i]);
    *generation = Cmd_ReadBe32(&raw[6]);
    return valid_params(params, max_rpm, max_ramp);
}

/* The previously committed slot remains valid while a new record is written. */
static int newest_slot(uint16_t address, uint32_t magic, uint16_t max_rpm, int32_t max_ramp,
                       MotionParams *params, uint32_t *generation)
{
    MotionParams other;
    uint32_t next = 0U;
    bool first = read_slot(address, magic, max_rpm, max_ramp, params, generation);
    bool second = read_slot(address + PARAM_SLOT_SIZE, magic, max_rpm, max_ramp, &other, &next);
    if (second && (!first || next - *generation < 0x80000000UL)) {
        *params = other;
        *generation = next;
        return 1;
    }
    return first ? 0 : -1;
}

void MotionAxis_LoadParams(MotionParams *params, uint16_t address, uint32_t magic,
                           uint16_t max_rpm, int32_t max_ramp)
{
    MotionParams stored;
    uint32_t generation = 0U;
    if (newest_slot(address, magic, max_rpm, max_ramp, &stored, &generation) >= 0)
        *params = stored;
}

static bool save_params(const MotionParams *params, uint16_t address, uint32_t magic,
                        uint16_t max_rpm, int32_t max_ramp)
{
    uint8_t raw[PARAM_RECORD_SIZE], readback[PARAM_RECORD_SIZE];
    MotionParams stored;
    uint32_t generation = 0U;
    unsigned i;
    if (newest_slot(address, magic, max_rpm, max_ramp, &stored, &generation) == 0)
        address += PARAM_SLOT_SIZE;
    Cmd_WriteBe32(raw, magic);
    Cmd_WriteBe16(&raw[4], PARAM_VERSION);
    Cmd_WriteBe32(&raw[6], generation + 1U);
    for (i = 0U; i < MOTION_PARAM_COUNT; ++i)
        Cmd_WriteBe32(&raw[PARAM_DATA_OFFSET + 4U * i], (uint32_t)params->value[i]);
    Cmd_WriteBe16(&raw[PARAM_CRC_OFFSET], ModbusRtu_Crc16(raw, PARAM_CRC_OFFSET));
    return M24C64_Write(address, raw, sizeof(raw)) && M24C64_Read(address, readback, sizeof(readback)) &&
           memcmp(raw, readback, sizeof(raw)) == 0;
}

RpcResult MotionAxis_ParamCommand(MotionParams *params, uint16_t address, uint32_t magic,
                                  uint16_t max_rpm, int32_t max_ramp,
                                  const uint8_t request[RPC_PAYLOAD_SIZE],
                                  uint8_t reply[RPC_PAYLOAD_SIZE])
{
    unsigned id = request[1];
    if (id == 0U || id > MOTION_PARAM_COUNT) return RPC_RANGE;
    if ((request[0] & 0x0FU) == 5U) {
        MotionParams next = *params;
        next.value[id - 1U] = Cmd_ReadBeI32(&request[2]);
        if (!valid_params(&next, max_rpm, max_ramp)) return RPC_RANGE;
        if (request[6] != 0U && !save_params(&next, address, magic, max_rpm, max_ramp))
            return RPC_DRIVE_ERROR;
        *params = next;
    }
    reply[2] = (uint8_t)id;
    Cmd_WriteBe32(&reply[3], (uint32_t)params->value[id - 1U]);
    return RPC_OK;
}

void MotionAxis_PositionReply(uint8_t reply[RPC_PAYLOAD_SIZE], int32_t um, uint8_t flags)
{
    Cmd_WriteBe32(&reply[2], (uint32_t)um);
    reply[6] = flags;
}

RpcResult MotionAxis_CheckRequest(const uint8_t request[RPC_PAYLOAD_SIZE], uint16_t max_rpm)
{
    unsigned op = request[0] & 0x0FU;
    unsigned used;
    switch (op) {
    case 0U:
        used = 4U;
        break;
    case 1U:
    case 2U:
        if (Cmd_ReadBe16(&request[5]) > max_rpm) return RPC_RANGE;
        return (request[7] & ~CMD_MOVE_ALLOW_SW_EXIT) == 0U ? RPC_OK : RPC_BAD_COMMAND;
    case 5U:
        used = 7U;
        break;
    case 6U:
    case 7U:
        used = 2U;
        break;
    default:
        used = 1U;
        break;
    }
    for (; used < RPC_PAYLOAD_SIZE; ++used) {
        if (request[used] != 0U) return RPC_BAD_COMMAND;
    }
    if ((op == 0U && (request[1] > 1U || Cmd_ReadBe16(&request[2]) > max_rpm)) ||
        (op == 5U && request[6] > 1U) ||
        (op == 7U && request[1] > 2U)) return RPC_RANGE;
    return RPC_OK;
}
