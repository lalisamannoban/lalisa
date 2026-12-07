#include "slave_app.h"
#include "rpc_work.h"
#include "can.h"
#include "cmsis_os2.h"
#include "eeprom_m24c64.h"
#include "faulhaber_drv.h"
#include "hl_gripper.h"
#include "rs485_slave.h"

static RpcWork work[RPC_CH_GRIP - RPC_CH_Y + 1U];
static uint32_t recovery_token;
static uint8_t recovering_mask;

static RpcWork *mailbox(RpcChannel channel)
{
    return &work[channel - RPC_CH_Y];
}

static void update_masks(void)
{
    uint8_t busy = 0U, homed = 0U, switches = 0U;
    RpcChannel channel;
    for (channel = RPC_CH_Y; channel <= RPC_CH_GRIP; ++channel) {
        uint8_t bit = (uint8_t)(1U << channel);
        if (RpcWork_Busy(mailbox(channel))) busy |= bit;
        if (channel == RPC_CH_GRIP) {
            if (HlGripper_Initialized()) homed |= bit;
        } else {
            if (Faulhaber_Homed(channel)) homed |= bit;
            if (Faulhaber_SwitchActive(channel)) switches |= bit;
        }
    }
    CanLink_SetLocalMasks(busy, homed, switches);
}

void SlaveApp_Init(void)
{
    Faulhaber_Init();
    M24C64_Init();
    Rs485Slave_Init();
    if (!CanLink_Init(RPC_BOARD_SLAVE, &hcan2, NULL)) Error_Handler();
    update_masks();
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_EnableIRQ(CAN2_RX0_IRQn);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    unsigned frame;
    for (frame = 0U; frame < 3U && HAL_CAN_GetRxFifoFillLevel(can, CAN_RX_FIFO0) != 0U; ++frame) {
        CAN_RxHeaderTypeDef header;
        uint8_t payload[RPC_PAYLOAD_SIZE];
        if (HAL_CAN_GetRxMessage(can, CAN_RX_FIFO0, &header, payload) != HAL_OK) break;
        if (can == &hcan1) Faulhaber_OnCan1Rx(&header, payload);
        else if (can == &hcan2) (void)CanLink_OnFrame(can, &header, payload);
    }
}

RpcResult CanLink_OnCommand(RpcChannel channel, const uint8_t *request)
{
    RpcResult result;
    if (channel < RPC_CH_Y || channel > RPC_CH_GRIP) return RPC_BAD_COMMAND;
    if (RpcWork_Busy(mailbox(channel))) return RPC_BUSY;
    result = channel == RPC_CH_GRIP ? HlGripper_CheckRequest(request) :
             Faulhaber_CheckRequest(channel, request);
    if (result == RPC_OK) RpcWork_Post(mailbox(channel), request);
    return result;
}

void CanLink_OnStop(uint8_t mask, uint8_t reason)
{
    RpcChannel channel;
    (void)reason;
    if (recovery_token != 0U) mask |= RPC_SLAVE_MASK;
    recovery_token = 0U;
    recovering_mask = 0U;
    for (channel = RPC_CH_Y; channel <= RPC_CH_GRIP; ++channel) {
        if ((mask & (1U << channel)) != 0U) {
            if (channel == RPC_CH_GRIP) HlGripper_Abort();
            else Faulhaber_Abort(channel);
            RpcWork_Stop(mailbox(channel));
        }
    }
}

RpcResult CanLink_OnRecover(void)
{
    RpcChannel channel;
    for (channel = RPC_CH_Y; channel <= RPC_CH_GRIP; ++channel) {
        if (RpcWork_Busy(mailbox(channel))) return RPC_BUSY;
    }
    recovery_token = CanLink_DeferRecovery();
    if (recovery_token == 0U) return RPC_NOT_READY;
    recovering_mask = RPC_SLAVE_MASK;
    for (channel = RPC_CH_Y; channel <= RPC_CH_GRIP; ++channel)
        mailbox(channel)->recovery_token = recovery_token;
    return RPC_OK;
}

/* A slave has no downstream bus. CanLink links both peer hooks on each board. */
void CanLink_OnPeerCompleted(RpcChannel channel, const uint8_t *reply, RpcResult result)
{
    (void)channel;
    (void)reply;
    (void)result;
}

void CanLink_OnPeerStatus(uint8_t state, uint8_t fault, uint8_t busy, uint8_t homed, uint8_t switches)
{
    (void)state;
    (void)fault;
    (void)busy;
    (void)homed;
    (void)switches;
}

void SlaveApp_LinkTask(void *argument)
{
    (void)argument;
    for (;;) {
        uint32_t irq = __get_PRIMASK();
        __disable_irq();
        update_masks();
        __set_PRIMASK(irq);
        CanLink_Tick();
        osDelay(1U);
    }
}

static void run_worker(RpcChannel channel)
{
    RpcWork *slot = mailbox(channel);
    bool gripper = channel == RPC_CH_GRIP;

    if (gripper) HlGripper_Start();
    else Faulhaber_Start(channel);
    for (;;) {
        uint8_t request[RPC_PAYLOAD_SIZE], reply[RPC_PAYLOAD_SIZE] = {0};
        uint32_t token = 0U, irq = __get_PRIMASK();
        RpcWorkKind action;
        RpcResult result;
        __disable_irq();
        action = RpcWork_Take(slot, &token, request);
        if (action != WORK_NONE) {
            if (gripper) ModbusRtu_Resume();
            else Faulhaber_Resume(channel);
        }
        __set_PRIMASK(irq);

        if (action == WORK_NONE) {
            osDelay(1U);
            continue;
        }
        if (action == WORK_STOP)
            result = gripper ? HlGripper_Halt() : Faulhaber_Halt(channel);
        else if (action == WORK_RECOVER)
            result = gripper ? HlGripper_Recover() : Faulhaber_Recover(channel);
        else
            result = gripper ? HlGripper_Execute(request, reply) : Faulhaber_Execute(channel, request, reply);

        irq = __get_PRIMASK();
        __disable_irq();
        slot->executing = false;
        if (action == WORK_RECOVER && slot->recovery_token == token)
            slot->recovery_token = 0U;
        update_masks();
        if (action == WORK_RECOVER && recovery_token == token) {
            recovering_mask &= (uint8_t)~(1U << channel);
            if (result != RPC_OK || recovering_mask == 0U) {
                (void)CanLink_PublishRecovery(token, result);
                recovery_token = 0U;
            }
        } else if (action == WORK_COMMAND) {
            RpcWork_Complete(channel, token, reply, result);
        }
        __set_PRIMASK(irq);
    }
}

void SlaveApp_YAxisTask(void *argument)
{
    (void)argument;
    run_worker(RPC_CH_Y);
}

void SlaveApp_ZAxisTask(void *argument)
{
    (void)argument;
    run_worker(RPC_CH_Z);
}

void SlaveApp_GripperTask(void *argument)
{
    (void)argument;
    run_worker(RPC_CH_GRIP);
}
