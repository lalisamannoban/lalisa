#include "faulhaber_drv.h"
#include "can.h"
#include "cmsis_os2.h"
#include "motion_axis.h"
#include <string.h>

#define SDO_TIMEOUT_MS 60U
#define AXIS_POLL_MS 5U
#define AXIS_MOVE_TIMEOUT_MS 45000U
#define FH_MAX_RPM 10000U
#define FH_IDLE_NOISE_RPM 2
#define FH_IDLE_POS_TOL 1
#define FH_IDLE_STABLE_MS 50U

#define OD_CONTROL 0x6040U
#define OD_STATUS 0x6041U
#define OD_MODE 0x6060U
#define OD_MODE_DISPLAY 0x6061U
#define OD_POSITION 0x6064U
#define OD_VELOCITY 0x606CU
#define OD_TARGET_POSITION 0x607AU
#define OD_PROFILE_SPEED 0x6081U
#define OD_ACCEL 0x6083U
#define OD_DECEL 0x6084U
#define OD_HOMING_METHOD 0x6098U
#define OD_TARGET_VELOCITY 0x60FFU

#define MODE_PP 1U
#define MODE_PV 3U
#define MODE_HOMING 6U
#define CTRL_ENABLE 0x000FU
#define CTRL_NEW_SETPOINT 0x003FU
#define CTRL_HALT 0x010FU
#define STATUS_FAULT 0x0008U
#define STATUS_TARGET 0x0400U
#define STATUS_ACK 0x1000U
#define STATUS_HOMING_ERROR 0x2000U

typedef struct {
    uint8_t node;
    GPIO_TypeDef *sw_port;
    uint16_t sw_pin;
    uint16_t home_rpm;
    uint16_t eeprom_address;
    uint32_t eeprom_magic;
    MotionParams params;
    volatile uint32_t sw_polarity;
    volatile uint32_t max_travel;
    volatile bool cancelled, stopping, homed, booted;
    volatile uint16_t emcy;
    volatile uint8_t heartbeat;
    bool stop_unconfirmed, disabled;
} Axis;

typedef struct {
    volatile bool waiting, received;
    uint8_t node;
    uint16_t index;
    uint8_t data[8];
} SdoReply;

static Axis axes[2] = {
    { .node = 2U, .sw_port = SW1_GPIO_Port, .sw_pin = SW1_Pin, .home_rpm = 300U,
      .eeprom_address = 0x0100U, .eeprom_magic = 0x46535931UL,
      .params = {{1000, 1600, 1600, -1, 450000, 1, 245, 4}},
      .sw_polarity = 1U, .max_travel = 450000U },
    { .node = 1U, .sw_port = SW2_GPIO_Port, .sw_pin = SW2_Pin, .home_rpm = 1000U,
      .eeprom_address = 0x0180U, .eeprom_magic = 0x46535A31UL,
      .params = {{3000, 1600, 1600, 1, 230000, 0, 1380, 1}},
      .sw_polarity = 0U, .max_travel = 230000U }
};
static osMutexId_t can1_mutex;
static SdoReply sdo_reply;

typedef enum { SWITCH_IGNORE, SWITCH_ACTIVE, SWITCH_INACTIVE } SwitchGuard;

static Axis *axis_of(RpcChannel channel)
{
    return &axes[channel - RPC_CH_Y];
}

static bool switch_active(const Axis *axis)
{
    return HAL_GPIO_ReadPin(axis->sw_port, axis->sw_pin) == (GPIO_PinState)axis->sw_polarity;
}

static uint32_t lock(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    return irq;
}

void Faulhaber_Init(void)
{
    static const osMutexAttr_t attributes = { .name = "CAN1 SDO", .attr_bits = osMutexPrioInherit };
    can1_mutex = osMutexNew(&attributes);
    if (can1_mutex == NULL) Error_Handler();
}

bool Faulhaber_Homed(RpcChannel channel)
{
    return axis_of(channel)->homed;
}

bool Faulhaber_SwitchActive(RpcChannel channel)
{
    return switch_active(axis_of(channel));
}

void Faulhaber_Abort(RpcChannel channel)
{
    Axis *axis = axis_of(channel);
    axis->stopping = true;
    axis->cancelled = true;
}

void Faulhaber_Resume(RpcChannel channel)
{
    axis_of(channel)->cancelled = false;
}

void Faulhaber_OnCan1Rx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
    unsigned i;
    if (header->IDE != CAN_ID_STD || header->RTR != CAN_RTR_DATA) return;
    for (i = 0U; i < 2U; ++i) {
        Axis *axis = &axes[i];
        if (header->StdId == 0x580U + axis->node && header->DLC == 8U &&
            sdo_reply.waiting && !sdo_reply.received && sdo_reply.node == axis->node &&
            data[1] == (uint8_t)sdo_reply.index && data[2] == (uint8_t)(sdo_reply.index >> 8) &&
            data[3] == 0U) {
            memcpy(sdo_reply.data, data, 8U);
            sdo_reply.received = true;
        } else if (header->StdId == 0x700U + axis->node && header->DLC == 1U) {
            axis->heartbeat = data[0];
            if (data[0] == 0U) {
                axis->homed = false;
                axis->booted = true;
                axis->emcy = 0U;
            }
        } else if (header->StdId == 0x080U + axis->node && header->DLC == 8U) {
            axis->emcy = (uint16_t)((uint16_t)data[1] << 8 | data[0]);
        }
    }
}

static RpcResult interrupted(const Axis *axis, SwitchGuard guard)
{
    if (axis->cancelled) return RPC_CANCELLED;
    if (guard != SWITCH_IGNORE && switch_active(axis) == (guard == SWITCH_ACTIVE))
        return RPC_LIMIT_HIT;
    return RPC_OK;
}

static RpcResult acquire_can1(Axis *axis, SwitchGuard guard)
{
    uint32_t start = HAL_GetTick();
    do {
        RpcResult result = interrupted(axis, guard);
        if (result != RPC_OK) return result;
        /* A halt takes the next free transaction between ordinary polls. */
        if ((axis->stopping || (!axes[0].stopping && !axes[1].stopping)) &&
            osMutexAcquire(can1_mutex, 1U) == osOK) return RPC_OK;
        osDelay(1U);
    } while (HAL_GetTick() - start < 2U * SDO_TIMEOUT_MS);
    return RPC_TIMEOUT;
}

static RpcResult sdo_exchange(Axis *axis, uint16_t index, unsigned size, bool download,
                              uint32_t *value, SwitchGuard guard)
{
    uint8_t frame[8] = {0};
    CAN_TxHeaderTypeDef header = {0};
    uint32_t start, irq, mailbox = 0U;
    RpcResult result = acquire_can1(axis, guard);
    unsigned i;

    if (result != RPC_OK) return result;
    header.StdId = 0x600U + axis->node;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    frame[0] = download ? (uint8_t)(0x23U | ((4U - size) << 2)) : 0x40U;
    frame[1] = (uint8_t)index;
    frame[2] = (uint8_t)(index >> 8);
    if (download) {
        for (i = 0U; i < size; ++i) frame[4U + i] = (uint8_t)(*value >> (8U * i));
    }
    start = HAL_GetTick();
    do {
        irq = lock();
        if (interrupted(axis, guard) != RPC_OK) {
            __set_PRIMASK(irq);
            break;
        }
        sdo_reply.node = axis->node;
        sdo_reply.index = index;
        sdo_reply.received = false;
        sdo_reply.waiting = true;
        if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) != 0U &&
            HAL_CAN_AddTxMessage(&hcan1, &header, frame, &mailbox) == HAL_OK) {
            __set_PRIMASK(irq);
            break;
        }
        sdo_reply.waiting = false;
        __set_PRIMASK(irq);
        osDelay(1U);
    } while (HAL_GetTick() - start < SDO_TIMEOUT_MS);

    while (mailbox != 0U &&
           (!sdo_reply.received || HAL_CAN_IsTxMessagePending(&hcan1, mailbox) != 0U) &&
           interrupted(axis, guard) == RPC_OK && HAL_GetTick() - start < SDO_TIMEOUT_MS)
        osDelay(1U);

    irq = lock();
    sdo_reply.waiting = false;
    result = interrupted(axis, guard);
    if (result == RPC_OK && (!sdo_reply.received || HAL_CAN_IsTxMessagePending(&hcan1, mailbox) != 0U))
        result = RPC_TIMEOUT;
    if (result == RPC_OK) {
        uint8_t expected = download ? 0x60U : (uint8_t)(0x43U | ((4U - size) << 2));
        result = sdo_reply.data[0] == expected ? RPC_OK : RPC_DRIVE_ERROR;
        if (result == RPC_OK && !download) {
            *value = 0U;
            for (i = 0U; i < size; ++i) *value |= (uint32_t)sdo_reply.data[4U + i] << (8U * i);
        }
    }
    if (mailbox != 0U && result != RPC_OK && HAL_CAN_IsTxMessagePending(&hcan1, mailbox) != 0U)
        (void)HAL_CAN_AbortTxRequest(&hcan1, mailbox);
    __set_PRIMASK(irq);

    (void)osMutexRelease(can1_mutex);
    return result;
}

static RpcResult sdo(Axis *axis, uint16_t index, unsigned size, bool download, uint32_t *value)
{
    return sdo_exchange(axis, index, size, download, value, SWITCH_IGNORE);
}

static RpcResult write(Axis *axis, uint16_t index, unsigned size, uint32_t value)
{
    return sdo(axis, index, size, true, &value);
}

static RpcResult read_i32(Axis *axis, uint16_t index, int32_t *value)
{
    uint32_t raw;
    RpcResult result = sdo(axis, index, 4U, false, &raw);
    if (result == RPC_OK)
        *value = raw <= INT32_MAX ? (int32_t)raw : -1 - (int32_t)(UINT32_MAX - raw);
    return result;
}

static bool is_enabled(uint32_t status)
{
    return (status & 0x006FU) == 0x0027U;
}

static RpcResult drive_ready(Axis *axis, SwitchGuard guard)
{
    uint32_t status;
    RpcResult result = sdo_exchange(axis, OD_STATUS, 2U, false, &status, guard);
    if (result != RPC_OK) return result;
    if (axis->emcy != 0U || (status & STATUS_FAULT) != 0U) return RPC_DRIVE_ERROR;
    return !axis->disabled && is_enabled(status) ? RPC_OK : RPC_NOT_READY;
}

static RpcResult wait_status(Axis *axis, uint16_t mask, uint16_t expected, bool guard_switch,
                             uint32_t timeout)
{
    uint32_t start = HAL_GetTick();
    do {
        uint32_t status;
        RpcResult result;
        if (axis->cancelled) return RPC_CANCELLED;
        if (guard_switch && switch_active(axis)) return RPC_LIMIT_HIT;
        result = sdo_exchange(axis, OD_STATUS, 2U, false, &status,
                              guard_switch ? SWITCH_ACTIVE : SWITCH_IGNORE);
        if (result != RPC_OK) return result;
        if ((mask & STATUS_FAULT) == 0U && ((status & STATUS_FAULT) != 0U || axis->emcy != 0U))
            return RPC_DRIVE_ERROR;
        if ((mask & STATUS_HOMING_ERROR) != 0U && (status & STATUS_HOMING_ERROR) != 0U)
            return RPC_DRIVE_ERROR;
        if ((status & mask) == expected) return RPC_OK;
        osDelay(AXIS_POLL_MS);
    } while (HAL_GetTick() - start < timeout);
    return RPC_TIMEOUT;
}

static RpcResult set_mode(Axis *axis, uint8_t mode)
{
    RpcResult result = write(axis, OD_MODE, 1U, mode);
    uint32_t start = HAL_GetTick();
    while (result == RPC_OK) {
        uint32_t actual;
        result = sdo(axis, OD_MODE_DISPLAY, 1U, false, &actual);
        if (result != RPC_OK || actual == mode) return result;
        if (HAL_GetTick() - start >= 500U) return RPC_TIMEOUT;
        osDelay(AXIS_POLL_MS);
    }
    return result;
}

static RpcResult enable(Axis *axis, bool clear)
{
    static const uint16_t words[] = {0x0006U, 0x0007U, CTRL_ENABLE};
    static const uint16_t states[] = {0x0021U, 0x0023U, 0x0027U};
    uint32_t status;
    unsigned i;
    RpcResult result = sdo(axis, OD_STATUS, 2U, false, &status);
    if (result != RPC_OK) return result;
    if (clear && ((status & STATUS_FAULT) != 0U || axis->emcy != 0U)) {
        /* Guarantee a 0 -> 1 rising edge on CiA 402 bit 7 (Fault Reset). */
        result = write(axis, OD_CONTROL, 2U, 0x0000U);
        if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, 0x0080U);
        if (result == RPC_OK) result = wait_status(axis, STATUS_FAULT, 0U, false, 500U);
        if (result == RPC_OK) {
            axis->emcy = 0U;
            result = sdo(axis, OD_STATUS, 2U, false, &status);
        }
    }
    if (result == RPC_OK && (status & 0x006FU) == 0x0007U)
        result = write(axis, OD_CONTROL, 2U, 0x0000U);
    if (result != RPC_OK) return result;
    /* Zero any retained PV target before a transition to operation enabled. */
    result = write(axis, OD_TARGET_VELOCITY, 4U, 0U);
    if (result == RPC_OK) result = set_mode(axis, MODE_PP);
    for (i = 0U; i < 3U && result == RPC_OK; ++i) {
        result = write(axis, OD_CONTROL, 2U, words[i]);
        if (result == RPC_OK) result = wait_status(axis, 0x006FU, states[i], false, 500U);
    }
    if (result == RPC_OK) {
        axis->disabled = false;
        axis->booted = false;
    }
    return result;
}

static RpcResult halt(Axis *axis)
{
    RpcResult result, zero;
    uint32_t irq = lock(), start, stable_since = 0U;
    int32_t min_pos = 0, max_pos = 0;
    unsigned samples = 0U;
    axis->stopping = true;
    __set_PRIMASK(irq);
    result = write(axis, OD_CONTROL, 2U, CTRL_HALT);
    zero = write(axis, OD_TARGET_VELOCITY, 4U, 0U);
    irq = lock();
    if (!axis->cancelled) axis->stopping = false;
    __set_PRIMASK(irq);
    start = HAL_GetTick();
    if (result == RPC_OK) result = zero;
    /* FAULHABER 0x606C velocity feedback exhibits +/-1..2 rpm idle noise;
     * confirm standstill by combining velocity band and position stability. */
    while (result == RPC_OK) {
        int32_t velocity, position;
        result = read_i32(axis, OD_VELOCITY, &velocity);
        if (result == RPC_OK) result = read_i32(axis, OD_POSITION, &position);
        if (result != RPC_OK) break;
        if (velocity < -FH_IDLE_NOISE_RPM || velocity > FH_IDLE_NOISE_RPM) {
            samples = 0U;
        } else {
            if (samples == 0U) {
                min_pos = max_pos = position;
                stable_since = HAL_GetTick();
            } else {
                if (position < min_pos) min_pos = position;
                if (position > max_pos) max_pos = position;
                if ((int64_t)max_pos - min_pos > FH_IDLE_POS_TOL) {
                    min_pos = max_pos = position;
                    stable_since = HAL_GetTick();
                    samples = 0U;
                }
            }
            ++samples;
            if (samples >= 3U && HAL_GetTick() - stable_since >= FH_IDLE_STABLE_MS) break;
        }
        if (HAL_GetTick() - start >= 1000U) {
            result = RPC_TIMEOUT;
            break;
        }
        osDelay(AXIS_POLL_MS);
    }
    axis->stop_unconfirmed = result != RPC_OK;
    return result;
}

RpcResult Faulhaber_Halt(RpcChannel channel)
{
    return halt(axis_of(channel));
}

static void start_node(Axis *axis)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8] = {1U, axis->node};
    uint32_t mailbox = 0U, irq, start;
    if (acquire_can1(axis, SWITCH_IGNORE) != RPC_OK) return;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 2U;
    irq = lock();
    if (!axis->cancelled) (void)HAL_CAN_AddTxMessage(&hcan1, &header, data, &mailbox);
    __set_PRIMASK(irq);
    start = HAL_GetTick();
    while (mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan1, mailbox) != 0U &&
           !axis->cancelled && HAL_GetTick() - start < 10U) osDelay(1U);
    if (mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan1, mailbox) != 0U)
        (void)HAL_CAN_AbortTxRequest(&hcan1, mailbox);
    (void)osMutexRelease(can1_mutex);
}

RpcResult Faulhaber_Recover(RpcChannel channel)
{
    Axis *axis = axis_of(channel);
    RpcResult result;
    start_node(axis);
    result = halt(axis);
    return result == RPC_OK ? enable(axis, true) : result;
}

void Faulhaber_Start(RpcChannel channel)
{
    Axis *axis = axis_of(channel);
    MotionAxis_LoadParams(&axis->params, axis->eeprom_address, axis->eeprom_magic,
                          FH_MAX_RPM, INT32_MAX);
    axis->sw_polarity = (uint32_t)axis->params.value[MOTION_PARAM_SW_POLARITY - 1U];
    axis->max_travel = (uint32_t)axis->params.value[MOTION_PARAM_MAX_TRAVEL_UM - 1U];
    start_node(axis);
    (void)enable(axis, false);
}

static RpcResult ramps(Axis *axis)
{
    RpcResult result = write(axis, OD_ACCEL, 4U, (uint32_t)axis->params.value[MOTION_PARAM_ACCEL - 1U]);
    if (result == RPC_OK)
        result = write(axis, OD_DECEL, 4U, (uint32_t)axis->params.value[MOTION_PARAM_DECEL - 1U]);
    return result;
}

static RpcResult seek_switch(Axis *axis, bool active, uint16_t rpm, uint32_t timeout)
{
    int32_t direction = axis->params.value[MOTION_PARAM_DIRECTION - 1U];
    int32_t velocity = active ? -direction * rpm : direction * rpm;
    RpcResult result = write(axis, OD_TARGET_VELOCITY, 4U, 0U);
    uint32_t start = HAL_GetTick();
    if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, CTRL_ENABLE);
    if (result == RPC_OK && switch_active(axis) != active)
        result = write(axis, OD_TARGET_VELOCITY, 4U, (uint32_t)velocity);
    while (result == RPC_OK && switch_active(axis) != active) {
        if (HAL_GetTick() - start >= timeout) return RPC_TIMEOUT;
        result = drive_ready(axis, active ? SWITCH_ACTIVE : SWITCH_INACTIVE);
        if (result == RPC_OK && switch_active(axis) != active) osDelay(AXIS_POLL_MS);
    }
    return result == RPC_OK || result == RPC_LIMIT_HIT ? halt(axis) : result;
}

static RpcResult zero_here(Axis *axis)
{
    RpcResult result = set_mode(axis, MODE_HOMING);
    if (result == RPC_OK) result = write(axis, OD_HOMING_METHOD, 1U, 35U);
    if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, CTRL_ENABLE);
    if (result == RPC_OK) result = wait_status(axis, STATUS_ACK, 0U, false, 500U);
    if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, 0x001FU);
    if (result == RPC_OK)
        result = wait_status(axis, STATUS_ACK | STATUS_TARGET | STATUS_HOMING_ERROR,
                             STATUS_ACK | STATUS_TARGET, false, 3000U);
    if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, CTRL_ENABLE);
    if (result == RPC_OK) result = set_mode(axis, MODE_PP);
    if (result == RPC_OK) {
        uint32_t irq = lock();
        if (!axis->booted && !axis->cancelled) axis->homed = true;
        else result = axis->cancelled ? RPC_CANCELLED : RPC_DRIVE_ERROR;
        __set_PRIMASK(irq);
    }
    return result;
}

static RpcResult home(Axis *axis, const uint8_t *request)
{
    uint16_t speed = Cmd_ReadBe16(&request[2]);
    RpcResult result;
    axis->homed = false;
    if (request[1] == 1U) return zero_here(axis); /* Drive-native method 35. */
    if (speed == 0U) speed = axis->home_rpm;
    result = ramps(axis);
    if (result == RPC_OK) result = set_mode(axis, MODE_PV);
    if (result == RPC_OK && switch_active(axis)) result = seek_switch(axis, false, speed, 5000U);
    if (result == RPC_OK) result = seek_switch(axis, true, speed, AXIS_MOVE_TIMEOUT_MS);
    if (result == RPC_OK) result = seek_switch(axis, false, speed > 1U ? speed / 2U : 1U, 5000U);
    if (result == RPC_OK && switch_active(axis)) result = RPC_LIMIT_HIT;
    return result == RPC_OK ? zero_here(axis) : result;
}

static RpcResult move(Axis *axis, const uint8_t *request)
{
    bool relative = (request[0] & 0x0FU) == 2U;
    int32_t requested = Cmd_ReadBeI32(&request[1]), current, target;
    uint16_t speed = Cmd_ReadBe16(&request[5]);
    int64_t delta;
    bool guard;
    RpcResult result = read_i32(axis, OD_POSITION, &current);
    if (result != RPC_OK) return result;
    result = MotionAxis_Target(&axis->params, axis->homed, relative, requested, current, &target);
    if (result != RPC_OK) return result;
    delta = ((int64_t)target - current) * axis->params.value[MOTION_PARAM_DIRECTION - 1U];
    if (delta == 0) return RPC_OK;
    guard = delta < 0;
    if (switch_active(axis) && (guard || (request[7] & CMD_MOVE_ALLOW_SW_EXIT) == 0U))
        return RPC_LIMIT_HIT;

    if (speed == 0U) speed = (uint16_t)axis->params.value[MOTION_PARAM_SPEED_RPM - 1U];
    result = set_mode(axis, MODE_PP);
    if (result == RPC_OK) result = ramps(axis);
    if (result == RPC_OK) result = write(axis, OD_PROFILE_SPEED, 4U, speed);
    /* Keep HALT asserted until the drive acknowledges the new target so a
     * prior partial STOP cannot briefly resume an interrupted setpoint. */
    if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, CTRL_HALT);
    if (result == RPC_OK) result = wait_status(axis, STATUS_ACK, 0U, guard, 500U);
    if (result == RPC_OK) result = write(axis, OD_TARGET_POSITION, 4U, (uint32_t)target);
    if (result == RPC_OK && switch_active(axis) &&
        (guard || (request[7] & CMD_MOVE_ALLOW_SW_EXIT) == 0U)) return RPC_LIMIT_HIT;
    if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, CTRL_HALT | CTRL_NEW_SETPOINT);
    if (result == RPC_OK) result = wait_status(axis, STATUS_ACK, STATUS_ACK, guard, 500U);
    if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, CTRL_ENABLE);
    if (result == RPC_OK) result = wait_status(axis, STATUS_TARGET, STATUS_TARGET, guard, AXIS_MOVE_TIMEOUT_MS);
    return result;
}

static RpcResult position_reply(Axis *axis, uint8_t *reply, bool query)
{
    int32_t position, um;
    uint32_t status = 0U;
    RpcResult result = read_i32(axis, OD_POSITION, &position);
    if (result != RPC_OK) return result;
    if (!MotionAxis_Micrometres(&axis->params, position, &um)) return RPC_RANGE;
    if (query) result = sdo(axis, OD_STATUS, 2U, false, &status);
    if (result == RPC_OK)
        MotionAxis_PositionReply(reply, um, (axis->homed ? CMD_POS_HOMED : 0U) |
            (query && switch_active(axis) ? CMD_POS_SW : 0U) |
            (query && ((status & STATUS_FAULT) != 0U || axis->emcy != 0U) ? CMD_POS_FAULT : 0U));
    return result;
}

RpcResult Faulhaber_CheckRequest(RpcChannel channel, const uint8_t *request)
{
    RpcResult result = MotionAxis_CheckRequest(request, FH_MAX_RPM);
    if (result == RPC_OK && (request[0] & 0x0FU) == 1U &&
        (uint32_t)Cmd_ReadBeI32(&request[1]) > axis_of(channel)->max_travel) return RPC_RANGE;
    return result;
}

RpcResult Faulhaber_Execute(RpcChannel channel, const uint8_t *request, uint8_t *reply)
{
    Axis *axis = axis_of(channel);
    unsigned op = request[0] & 0x0FU;
    RpcResult result;
    uint32_t status;

    if (axis->stop_unconfirmed && op != 4U && op != 6U) return RPC_FAULT_LOCKED;
    switch (op) {
    case 0U:
    case 1U:
    case 2U:
    case 3U:
        if (axis->booted && !axis->disabled) {
            start_node(axis);
            result = enable(axis, false);
            if (result != RPC_OK) return result;
        }
        result = drive_ready(axis, SWITCH_IGNORE);
        if (result != RPC_OK) return result;
        if (op == 0U) result = home(axis, request);
        else if (op == 3U) {
            axis->homed = false;
            result = halt(axis);
            if (result == RPC_OK) result = zero_here(axis);
        } else result = move(axis, request);
        if (result != RPC_OK) {
            if (result != RPC_CANCELLED && result != RPC_RANGE) (void)halt(axis);
            return result;
        }
        if (op == 0U || op == 3U) {
            MotionAxis_PositionReply(reply, 0, CMD_POS_HOMED);
            return RPC_OK;
        }
        return position_reply(axis, reply, false);
    case 4U:
        return position_reply(axis, reply, true);
    case 5U:
    case 6U:
        result = MotionAxis_ParamCommand(&axis->params, axis->eeprom_address, axis->eeprom_magic,
                                         FH_MAX_RPM, INT32_MAX, request, reply);
        axis->sw_polarity = (uint32_t)axis->params.value[MOTION_PARAM_SW_POLARITY - 1U];
        axis->max_travel = (uint32_t)axis->params.value[MOTION_PARAM_MAX_TRAVEL_UM - 1U];
        return result;
    case 7U:
        if (request[1] == 0U) {
            result = halt(axis);
            if (result == RPC_OK) result = write(axis, OD_CONTROL, 2U, 0x0006U);
            if (result == RPC_OK) result = wait_status(axis, 0x006FU, 0x0021U, false, 500U);
            if (result == RPC_OK) axis->disabled = true;
        } else {
            start_node(axis);
            result = enable(axis, request[1] == 2U);
        }
        if (result == RPC_OK) result = sdo(axis, OD_STATUS, 2U, false, &status);
        if (result == RPC_OK) {
            reply[2] = request[1];
            reply[3] = is_enabled(status);
        }
        return result;
    default:
        return RPC_BAD_COMMAND;
    }
}
