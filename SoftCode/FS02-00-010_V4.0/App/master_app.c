#include "master_app.h"
#include "rpc_work.h"
#include "can.h"
#include "leadshine_x.h"
#include "rs485_master.h"
#include "ws2812.h"
#include "cmsis_os2.h"

static RpcWork x_work;
static volatile bool led_pending;

static void update_masks(void)
{
    CanLink_SetLocalMasks(RpcWork_Busy(&x_work) ? RPC_MASK_X : 0U,
                          LeadshineX_Homed() ? RPC_MASK_X : 0U,
                          LeadshineX_SwitchActive() ? RPC_MASK_X : 0U);
}

void MasterApp_Init(void)
{
    Rs485Master_Init();
    if (!CanLink_Init(RPC_BOARD_MASTER, &hcan1, &hcan2)) Error_Handler();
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
        (void)CanLink_OnFrame(can, &header, payload);
    }
}

RpcResult CanLink_OnCommand(RpcChannel channel, const uint8_t *request)
{
    RpcResult result;
    if (channel == RPC_CH_CONTROL && request[0] == CMD_LED_SET) {
        /* CanLink has already validated the mode/index and clamped R/G/B. */
        if (request[1] == 0U) Ws2812_SetAll(request[2], request[3], request[4]);
        else (void)Ws2812_SetPixel(request[5], request[2], request[3], request[4]);
        led_pending = true;
        return RPC_OK;
    }
    if (channel != RPC_CH_X) return RPC_BAD_COMMAND;
    if (RpcWork_Busy(&x_work)) return RPC_BUSY;
    result = LeadshineX_CheckRequest(request);
    if (result == RPC_OK) RpcWork_Post(&x_work, request);
    return result;
}

void CanLink_OnStop(uint8_t mask, uint8_t reason)
{
    (void)reason;
    if ((mask & RPC_MASK_X) != 0U || x_work.recovery_token != 0U) {
        LeadshineX_RequestStop();
        RpcWork_Stop(&x_work);
    }
}

RpcResult CanLink_OnRecover(void)
{
    if (RpcWork_Busy(&x_work)) return RPC_BUSY;
    x_work.recovery_token = CanLink_DeferRecovery();
    return x_work.recovery_token != 0U ? RPC_OK : RPC_NOT_READY;
}

void CanLink_OnPeerCompleted(RpcChannel channel, const uint8_t *reply, RpcResult result)
{
    /* CanLink owns the route and publishes the upstream reply. */
    (void)channel;
    (void)reply;
    (void)result;
}

void CanLink_OnPeerStatus(uint8_t state, uint8_t fault, uint8_t busy, uint8_t homed, uint8_t switches)
{
    /* CanLink includes the peer masks in its status and heartbeat replies. */
    (void)state;
    (void)fault;
    (void)busy;
    (void)homed;
    (void)switches;
}

void MasterApp_LinkTask(void *argument)
{
    (void)argument;
    for (;;) {
        uint32_t irq = __get_PRIMASK();
        bool show;
        __disable_irq();
        update_masks();
        show = led_pending;
        led_pending = false;
        __set_PRIMASK(irq);

        CanLink_Tick();
        if (show && !Ws2812_Show()) led_pending = true;
        osDelay(1U);
    }
}

void MasterApp_XAxisTask(void *argument)
{
    (void)argument;
    LeadshineX_LoadParams();
    for (;;) {
        uint8_t request[RPC_PAYLOAD_SIZE], reply[RPC_PAYLOAD_SIZE] = {0};
        uint32_t token = 0U, irq = __get_PRIMASK();
        RpcWorkKind action;
        RpcResult result;
        __disable_irq();
        action = RpcWork_Take(&x_work, &token, request);
        if (action != WORK_NONE) ModbusRtu_Resume();
        __set_PRIMASK(irq);

        if (action == WORK_NONE) {
            osDelay(1U);
            continue;
        }
        if (action == WORK_STOP) result = LeadshineX_Halt();
        else if (action == WORK_RECOVER) result = LeadshineX_Recover();
        else result = LeadshineX_Execute(request, reply);

        irq = __get_PRIMASK();
        __disable_irq();
        x_work.executing = false;
        if (action == WORK_RECOVER && x_work.recovery_token == token)
            x_work.recovery_token = 0U;
        update_masks();
        if (action == WORK_RECOVER) (void)CanLink_PublishRecovery(token, result);
        else if (action == WORK_COMMAND) RpcWork_Complete(RPC_CH_X, token, reply, result);
        __set_PRIMASK(irq);
    }
}
