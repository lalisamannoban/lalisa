#include "leadshine_x.h"
#include "rs485_master.h"
#include "motion_axis.h"
#include "cmsis_os2.h"
#include "main.h"

#define X_NODE 1U
#define X_IO_TIMEOUT_MS 25U
#define X_MOVE_TIMEOUT_MS 45000U
#define X_HOME_TIMEOUT_MS 45000U
#define X_BLIND_MS 150U
#define X_POLL_MS 5U
#define X_IDLE_NOISE_RPM 2
#define X_MAX_RPM 6000U
#define X_MAX_RAMP 10000
#define X_PARAM_ADDRESS 0x0100U
#define X_PARAM_MAGIC 0x46535831UL

#define REG_CONTROL 0x6002U
#define REG_STATUS 0x0B05U
#define REG_VELOCITY 0x0B09U
#define REG_POSITION 0x602CU
#define REG_HOME_SPEED 0x600FU
#define REG_PR1 0x6208U
#define REG_ALARM_CONTROL 0x1801U
#define REG_DI_FUNCTION 0x0401U
#define DI_COUNT 6U
#define DI_SRV_ON_NO 0x03U
#define DI_SRV_ON_NC 0x83U
#define DI_INVALID 0U
#define ENABLE_BACKUP_MAGIC 0x58530000UL

#define CTRL_TRIGGER_PR1 0x0011U
#define CTRL_HOME 0x0020U
#define CTRL_ZERO 0x0021U
#define CTRL_STOP 0x0040U
#define STATUS_RDY (1U << 0)
#define STATUS_RUN (1U << 1)
#define STATUS_ERR (1U << 2)
#define STATUS_HOME_OK (1U << 3)
#define STATUS_INP (1U << 4)

static MotionParams params = {{600, 300, 300, -1, 2000000, 0, 1000, 1}};
static volatile bool homed;
static volatile uint32_t switch_polarity;
static volatile int32_t max_travel = 2000000;
static bool stop_unconfirmed;
static bool disabled;

void LeadshineX_LoadParams(void)
{
    MotionAxis_LoadParams(&params, X_PARAM_ADDRESS, X_PARAM_MAGIC, X_MAX_RPM, X_MAX_RAMP);
    switch_polarity = (uint32_t)params.value[MOTION_PARAM_SW_POLARITY - 1U];
    max_travel = params.value[MOTION_PARAM_MAX_TRAVEL_UM - 1U];
    disabled = (RTC->BKP17R & 0xFFFF0000UL) == ENABLE_BACKUP_MAGIC;
}

bool LeadshineX_Homed(void)
{
    return homed;
}

bool LeadshineX_SwitchActive(void)
{
    return HAL_GPIO_ReadPin(SW1_GPIO_Port, SW1_Pin) == (GPIO_PinState)switch_polarity;
}

void LeadshineX_RequestStop(void)
{
    ModbusRtu_Cancel();
}

static RpcResult read(uint16_t reg, uint16_t count, uint16_t *values)
{
    return Rs485Master_ReadRegs(X_NODE, reg, count, values, X_IO_TIMEOUT_MS);
}

static RpcResult write(uint16_t reg, uint16_t value)
{
    return Rs485Master_WriteReg(X_NODE, reg, value, X_IO_TIMEOUT_MS);
}

static RpcResult trigger(uint16_t value)
{
    /* A lost transmit echo must never trigger a second relative move. */
    return ModbusRtu_WriteReg(X_NODE, REG_CONTROL, value, X_IO_TIMEOUT_MS, false);
}

static RpcResult read_position(int32_t *units)
{
    uint16_t raw[2];
    RpcResult result = read(REG_POSITION, 2U, raw);
    if (result == RPC_OK) {
        uint8_t bytes[4];
        Cmd_WriteBe16(bytes, raw[0]);
        Cmd_WriteBe16(&bytes[2], raw[1]);
        *units = Cmd_ReadBeI32(bytes);
    }
    return result;
}

static int32_t signed_rpm(uint16_t raw)
{
    return raw <= 0x7FFFU ? (int32_t)raw : (int32_t)raw - 65536;
}

static bool is_idle_rpm(uint16_t raw)
{
    int32_t rpm = signed_rpm(raw);
    return rpm >= -X_IDLE_NOISE_RPM && rpm <= X_IDLE_NOISE_RPM;
}

static RpcResult wait_status(uint16_t set, uint16_t clear, bool guard_switch, uint32_t timeout)
{
    uint32_t start = HAL_GetTick();
    do {
        uint16_t status;
        RpcResult result;
        if (ModbusRtu_Cancelled()) return RPC_CANCELLED;
        if (guard_switch && LeadshineX_SwitchActive()) return RPC_LIMIT_HIT;
        result = guard_switch ?
            ModbusRtu_ReadGuarded(X_NODE, REG_STATUS, &status, X_IO_TIMEOUT_MS, LeadshineX_SwitchActive) :
            read(REG_STATUS, 1U, &status);
        if (result != RPC_OK) return result;
        if ((status & STATUS_ERR) != 0U && (clear & STATUS_ERR) == 0U) return RPC_DRIVE_ERROR;
        if ((status & (set | clear)) == set) return RPC_OK;
        osDelay(X_POLL_MS);
    } while (HAL_GetTick() - start < timeout);
    return RPC_TIMEOUT;
}

/* On Leadshine iSV2-RS/L7-RS drives, 0x0B05 bit1 (RUN) stays 1 whenever the
 * servo is enabled. Confirm arrival via INP/HOME_OK plus filtered speed near 0. */
static RpcResult wait_settled(uint16_t set, bool guard_switch, uint32_t timeout)
{
    uint32_t start = HAL_GetTick();
    do {
        uint16_t status, velocity;
        RpcResult result;
        if (ModbusRtu_Cancelled()) return RPC_CANCELLED;
        if (guard_switch && LeadshineX_SwitchActive()) return RPC_LIMIT_HIT;
        result = guard_switch ?
            ModbusRtu_ReadGuarded(X_NODE, REG_STATUS, &status, X_IO_TIMEOUT_MS, LeadshineX_SwitchActive) :
            read(REG_STATUS, 1U, &status);
        if (result != RPC_OK) return result;
        if ((status & STATUS_ERR) != 0U) return RPC_DRIVE_ERROR;
        if ((status & set) == set) {
            result = guard_switch ?
                ModbusRtu_ReadGuarded(X_NODE, REG_VELOCITY, &velocity, X_IO_TIMEOUT_MS, LeadshineX_SwitchActive) :
                read(REG_VELOCITY, 1U, &velocity);
            if (result != RPC_OK) return result;
            if (is_idle_rpm(velocity)) return RPC_OK;
        }
        osDelay(X_POLL_MS);
    } while (HAL_GetTick() - start < timeout);
    return RPC_TIMEOUT;
}

RpcResult LeadshineX_Halt(void)
{
    RpcResult result = write(REG_CONTROL, CTRL_STOP);
    if (result == RPC_OK) {
        uint32_t start = HAL_GetTick();
        uint16_t velocity;
        unsigned stable = 0U;
        do {
            result = read(REG_VELOCITY, 1U, &velocity);
            if (result != RPC_OK) break;
            if (is_idle_rpm(velocity)) {
                if (++stable >= 2U) break;
            } else {
                stable = 0U;
            }
            if (HAL_GetTick() - start >= 1000U) {
                result = RPC_TIMEOUT;
                break;
            }
            osDelay(X_POLL_MS);
        } while (true);
    }
    stop_unconfirmed = result != RPC_OK;
    return result;
}

static RpcResult write_pr1(uint16_t mode, int32_t target, uint16_t rpm)
{
    uint32_t bits = (uint32_t)target;
    uint16_t registers[6] = { mode, (uint16_t)(bits >> 16), (uint16_t)bits, rpm,
                             (uint16_t)params.value[MOTION_PARAM_ACCEL - 1U],
                             (uint16_t)params.value[MOTION_PARAM_DECEL - 1U] };
    return Rs485Master_WriteRegs(X_NODE, REG_PR1, registers, 6U, X_IO_TIMEOUT_MS);
}

static bool switch_inactive(void)
{
    return !LeadshineX_SwitchActive();
}

static RpcResult seek_switch(bool active, uint16_t speed, uint32_t timeout)
{
    int32_t direction = params.value[MOTION_PARAM_DIRECTION - 1U];
    int32_t signed_speed = active ? -direction * speed : direction * speed;
    /* PR velocity is specified as a signed 16-bit speed in PR1_SPEED. */
    RpcResult result = write_pr1(0x0002U, 0, (uint16_t)signed_speed);
    uint32_t start = HAL_GetTick();
    if (result != RPC_OK || LeadshineX_SwitchActive() == active) return result;
    result = trigger(CTRL_TRIGGER_PR1);
    while (result == RPC_OK && LeadshineX_SwitchActive() != active) {
        uint16_t status;
        if (ModbusRtu_Cancelled()) return RPC_CANCELLED;
        if (HAL_GetTick() - start >= timeout) return RPC_TIMEOUT;
        result = ModbusRtu_ReadGuarded(X_NODE, REG_STATUS, &status, X_IO_TIMEOUT_MS,
                                      active ? LeadshineX_SwitchActive : switch_inactive);
        if (result == RPC_OK && (status & STATUS_ERR) != 0U) return RPC_DRIVE_ERROR;
        if (result == RPC_OK && LeadshineX_SwitchActive() != active) osDelay(1U);
    }
    return result == RPC_OK || result == RPC_LIMIT_HIT ? LeadshineX_Halt() : result;
}

static RpcResult zero_position(void)
{
    RpcResult result = trigger(CTRL_ZERO);
    if (result == RPC_OK) homed = true;
    return result;
}

static RpcResult home(uint8_t mode, uint16_t rpm)
{
    RpcResult result;
    homed = false;
    if (rpm == 0U) rpm = 200U;
    if (mode == 0U) {
        if (LeadshineX_SwitchActive()) {
            result = seek_switch(false, rpm, 5000U);
            if (result != RPC_OK) return result;
        }
        result = seek_switch(true, rpm, X_HOME_TIMEOUT_MS);
        if (result == RPC_OK)
            result = seek_switch(false, rpm > 1U ? rpm / 2U : 1U, 5000U);
        if (result == RPC_OK && LeadshineX_SwitchActive()) result = RPC_LIMIT_HIT;
        if (result == RPC_OK) result = zero_position();
    } else {
        uint16_t registers[4] = {rpm, rpm, (uint16_t)params.value[MOTION_PARAM_ACCEL - 1U],
                                          (uint16_t)params.value[MOTION_PARAM_DECEL - 1U]};
        result = Rs485Master_WriteRegs(X_NODE, REG_HOME_SPEED, registers, 4U, X_IO_TIMEOUT_MS);
        if (result == RPC_OK) result = trigger(CTRL_HOME);
        if (result == RPC_OK) {
            uint32_t start = HAL_GetTick();
            while (HAL_GetTick() - start < X_BLIND_MS && !ModbusRtu_Cancelled()) osDelay(1U);
            result = wait_settled(STATUS_HOME_OK, false, X_HOME_TIMEOUT_MS);
        }
        if (result == RPC_OK) homed = true;
    }
    return result;
}

static bool switch_blocks(bool negative, bool positive, uint8_t flags)
{
    return LeadshineX_SwitchActive() &&
           (negative || (positive && (flags & CMD_MOVE_ALLOW_SW_EXIT) == 0U));
}

static RpcResult move(const uint8_t *request)
{
    bool relative = request[0] == CMD_X_MOVE_REL;
    int32_t requested = Cmd_ReadBeI32(&request[1]);
    uint16_t rpm = Cmd_ReadBe16(&request[5]);
    int32_t current, target;
    int32_t direction = params.value[MOTION_PARAM_DIRECTION - 1U];
    int64_t delta;
    uint32_t start;
    RpcResult result = read_position(&current);

    if (result != RPC_OK) return result;
    result = MotionAxis_Target(&params, homed, relative, requested, current, &target);
    if (result != RPC_OK) return result;
    delta = ((int64_t)target - current) * direction;
    if (delta == 0) return RPC_OK;
    if (switch_blocks(delta < 0, delta > 0, request[7])) return RPC_LIMIT_HIT;
    if (rpm == 0U) rpm = (uint16_t)params.value[MOTION_PARAM_SPEED_RPM - 1U];
    /* Use the actual feedback origin for relative moves, including after STOP. */
    result = write_pr1(0x0001U, target, rpm);
    if (result != RPC_OK) return result;
    if (switch_blocks(delta < 0, delta > 0, request[7])) return RPC_LIMIT_HIT;
    result = trigger(CTRL_TRIGGER_PR1);
    if (result != RPC_OK) return result;
    start = HAL_GetTick();
    while (HAL_GetTick() - start < X_BLIND_MS) {
        if (ModbusRtu_Cancelled()) return RPC_CANCELLED;
        if (delta < 0 && LeadshineX_SwitchActive()) return RPC_LIMIT_HIT;
        osDelay(1U);
    }
    return wait_settled(STATUS_INP, delta < 0, X_MOVE_TIMEOUT_MS);
}

static RpcResult enable(bool on)
{
    uint32_t saved = RTC->BKP17R;
    unsigned di;
    uint16_t reg, function;
    RpcResult result;

    if ((saved & 0xFFFF0000UL) == ENABLE_BACKUP_MAGIC) {
        di = (unsigned)(saved >> 8) & 0xFFU;
        function = (uint16_t)saved & 0xFFU;
        if (di >= DI_COUNT || (function != DI_SRV_ON_NO && function != DI_SRV_ON_NC))
            return RPC_DRIVE_ERROR;
    } else {
        uint16_t status;
        if (on) {
            result = read(REG_STATUS, 1U, &status);
            if (result != RPC_OK) return result;
            if ((status & STATUS_ERR) != 0U) return RPC_DRIVE_ERROR;
            return (status & STATUS_RDY) != 0U ? RPC_OK : RPC_NOT_READY;
        }
        /* Save the installed SRV-ON assignment across MCU resets. Removing
           that assignment inhibits the drive without inverting external I/O. */
        for (di = 0U; di < DI_COUNT; ++di) {
            result = read((uint16_t)(REG_DI_FUNCTION + 2U * di), 1U, &function);
            if (result != RPC_OK) return result;
            if (function == DI_SRV_ON_NO || function == DI_SRV_ON_NC) break;
        }
        if (di == DI_COUNT) return RPC_NOT_READY;
        saved = ENABLE_BACKUP_MAGIC | ((uint32_t)di << 8) | function;
        RTC->BKP17R = saved;
        if (RTC->BKP17R != saved) return RPC_DRIVE_ERROR;
    }

    reg = (uint16_t)(REG_DI_FUNCTION + 2U * di);
    {
        uint16_t installed, before;
        uint16_t set_mask, clear_mask;
        result = read(REG_STATUS, 1U, &before);
        if (result != RPC_OK) return result;
        result = read(reg, 1U, &installed);
        if (result != RPC_OK) return result;
        if (installed != DI_INVALID && installed != function) return RPC_DRIVE_ERROR;
        disabled = true;
        if (installed != (on ? function : DI_INVALID)) {
            result = write(reg, on ? function : DI_INVALID);
            if (result != RPC_OK) return result;
        }
        /* Support both iSV2-RS (RUN reflects Servo-ON while RDY stays 1) and
         * firmware variants where RDY itself clears when SRV-ON is removed. */
        if (!on && installed == DI_INVALID &&
            ((before & STATUS_RDY) == 0U || (before & STATUS_RUN) == 0U)) {
            result = RPC_OK;
        } else if (on) {
            set_mask = ((before & (STATUS_RDY | STATUS_RUN)) == STATUS_RDY) ?
                       (STATUS_RDY | STATUS_RUN) : STATUS_RDY;
            clear_mask = 0U;
            result = wait_status(set_mask, clear_mask, false, 500U);
        } else {
            set_mask = 0U;
            clear_mask = (before & STATUS_RUN) != 0U ? STATUS_RUN : STATUS_RDY;
            result = wait_status(set_mask, clear_mask, false, 500U);
        }
    }
    if (on && result == RPC_OK) {
        RTC->BKP17R = 0U;
        disabled = false;
    }
    return result;
}

RpcResult LeadshineX_Recover(void)
{
    uint16_t status;
    RpcResult result = LeadshineX_Halt();
    if (result == RPC_OK) result = read(REG_STATUS, 1U, &status);
    if (result == RPC_OK && (status & STATUS_ERR) != 0U)
        result = write(REG_ALARM_CONTROL, 0x1111U);
    if (result == RPC_OK && (status & STATUS_ERR) != 0U)
        result = wait_status(0U, STATUS_ERR, false, 500U);
    return result == RPC_OK ? enable(true) : result;
}

RpcResult LeadshineX_CheckRequest(const uint8_t *request)
{
    RpcResult result = MotionAxis_CheckRequest(request, X_MAX_RPM);
    if (result == RPC_OK && request[0] == CMD_X_MOVE_ABS &&
        Cmd_ReadBeI32(&request[1]) > max_travel) return RPC_RANGE;
    return result;
}

RpcResult LeadshineX_Execute(const uint8_t *request, uint8_t *reply)
{
    RpcResult result;
    int32_t units, um;
    uint16_t status;
    uint8_t command = request[0];
    if (stop_unconfirmed && command != CMD_X_GET_POS && command != CMD_X_GET_MOTION)
        return RPC_FAULT_LOCKED;

    switch (command) {
    case CMD_X_HOME:
    case CMD_X_SET_ZERO:
    case CMD_X_MOVE_ABS:
    case CMD_X_MOVE_REL:
        result = read(REG_STATUS, 1U, &status);
        if (result != RPC_OK) return result;
        if ((status & STATUS_ERR) != 0U) return RPC_DRIVE_ERROR;
        if (disabled || (status & STATUS_RDY) == 0U) return RPC_NOT_READY;
        if (command == CMD_X_HOME) result = home(request[1], Cmd_ReadBe16(&request[2]));
        else if (command == CMD_X_SET_ZERO) {
            homed = false;
            result = LeadshineX_Halt();
            if (result == RPC_OK) result = zero_position();
        } else result = move(request);
        if (result != RPC_OK) {
            if (result != RPC_CANCELLED && result != RPC_RANGE && result != RPC_BUSY)
                (void)LeadshineX_Halt();
            return result;
        }
        if (command == CMD_X_HOME || command == CMD_X_SET_ZERO) {
            MotionAxis_PositionReply(reply, 0, CMD_POS_HOMED);
            return RPC_OK;
        }
        break;
    case CMD_X_GET_POS:
        break;
    case CMD_X_SET_MOTION:
    case CMD_X_GET_MOTION:
        result = MotionAxis_ParamCommand(&params, X_PARAM_ADDRESS, X_PARAM_MAGIC, X_MAX_RPM,
                                         X_MAX_RAMP, request, reply);
        switch_polarity = (uint32_t)params.value[MOTION_PARAM_SW_POLARITY - 1U];
        max_travel = params.value[MOTION_PARAM_MAX_TRAVEL_UM - 1U];
        return result;
    case CMD_X_ENABLE:
        if (request[1] == 2U) {
            result = write(REG_ALARM_CONTROL, 0x1111U);
            if (result == RPC_OK) result = wait_status(0U, STATUS_ERR, false, 500U);
        } else {
            result = request[1] == 0U ? LeadshineX_Halt() : RPC_OK;
            if (result == RPC_OK) result = enable(request[1] == 1U);
        }
        if (result == RPC_OK) {
            result = read(REG_STATUS, 1U, &status);
            if (result == RPC_OK) {
                reply[2] = request[1];
                reply[3] = !disabled && (status & (STATUS_RDY | STATUS_ERR)) == STATUS_RDY;
            }
        }
        return result;
    default:
        return RPC_BAD_COMMAND;
    }

    result = read_position(&units);
    if (result != RPC_OK) return result;
    if (!MotionAxis_Micrometres(&params, units, &um)) return RPC_RANGE;
    if (command == CMD_X_GET_POS) {
        result = read(REG_STATUS, 1U, &status);
        if (result != RPC_OK) return result;
    } else status = 0U;
    MotionAxis_PositionReply(reply, um, (homed ? CMD_POS_HOMED : 0U) |
        (command == CMD_X_GET_POS && LeadshineX_SwitchActive() ? CMD_POS_SW : 0U) |
        ((status & STATUS_ERR) != 0U ? CMD_POS_FAULT : 0U));
    return RPC_OK;
}
