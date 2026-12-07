#include "../Shared/stm32/can_link.h"
#include <assert.h>
#include <stddef.h>
#include <string.h>

typedef struct {
    CAN_HandleTypeDef *bus;
    CAN_TxHeaderTypeDef header;
    uint8_t data[8];
} CapturedFrame;

RTC_TypeDef test_rtc;
RCC_TypeDef test_rcc;
bool test_pwr_clock;
static bool oscillator_ok, defer_recover;
static uint32_t recovery_token;
static CAN_HandleTypeDef upstream, downstream;
static CapturedFrame tx[256];
static unsigned tx_count;
static uint32_t now, irq_mask, tokens[RPC_MOTION_CHANNELS];
static unsigned command_count, stop_count, recover_count, peer_count, peer_status_count;
static uint8_t local_board, up_generation, down_generation, stopped_mask, stop_reason;
static uint8_t led[8];
static BoardStatus state_at_stop;
static RpcChannel last_peer_channel;
static RpcResult last_peer_result;

uint32_t HAL_GetTick(void) { return now; }
uint32_t TestHal_GetPrimask(void) { return irq_mask; }
void TestHal_DisableIrq(void) { irq_mask = 1U; }
void TestHal_SetPrimask(uint32_t value) { irq_mask = value; }

void HAL_PWR_EnableBkUpAccess(void)
{
    assert(test_pwr_clock);
}

HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *oscillator)
{
    assert(oscillator->OscillatorType == RCC_OSCILLATORTYPE_LSI);
    assert(oscillator->LSIState == RCC_LSI_ON);
    return oscillator_ok ? HAL_OK : HAL_ERROR;
}

uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can)
{
    return can->blocked ? 0U : 3U;
}

uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *can, uint32_t mailboxes)
{
    return (can->pending & mailboxes) != 0U;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *header,
                                      uint8_t data[], uint32_t *mailbox)
{
    assert(tx_count < sizeof(tx) / sizeof(tx[0]));
    assert(irq_mask == 1U && !can->blocked);
    assert(header->DLC == 8U && header->RTR == CAN_RTR_DATA && header->TransmitGlobalTime == 0U);
    tx[tx_count].bus = can;
    tx[tx_count].header = *header;
    memcpy(tx[tx_count].data, data, 8U);
    ++tx_count;
    *mailbox = CAN_TX_MAILBOX0;
    if (can->hold) can->pending = *mailbox;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailboxes)
{
    assert((can->pending & mailboxes) != 0U);
    ++can->aborts;
    can->pending &= ~mailboxes;
    return HAL_OK;
}

RpcResult CanLink_OnCommand(RpcChannel channel, const uint8_t payload[8])
{
    assert(irq_mask == 1U);
    ++command_count;
    if (payload[0] == CMD_LED_SET) {
        assert(channel == RPC_CH_CONTROL);
        memcpy(led, payload, sizeof(led));
    } else if (payload[0] == CMD_X_GET_POS) {
        uint8_t response[8] = {0, CMD_X_GET_POS, 0, 0, 0, 3, CMD_POS_HOMED | CMD_POS_SW};
        assert(CanLink_CompleteDispatch(response));
    } else {
        assert(Cmd_IsMotionChannel(channel));
        tokens[channel] = CanLink_DispatchToken();
        assert(tokens[channel] != 0U);
    }
    return RPC_OK;
}

void CanLink_OnStop(uint8_t mask, uint8_t reason)
{
    BoardState status;
    assert(irq_mask == 1U);
    CanLink_GetBoardState(&status);
    state_at_stop = status.state;
    ++stop_count;
    stopped_mask = mask;
    stop_reason = reason;
}

RpcResult CanLink_OnRecover(void)
{
    assert(irq_mask == 1U);
    ++recover_count;
    if (defer_recover) {
        recovery_token = CanLink_DeferRecovery();
        assert(recovery_token != 0U);
    }
    return RPC_OK;
}

void CanLink_OnPeerCompleted(RpcChannel channel, const uint8_t payload[8], RpcResult result)
{
    assert(irq_mask == 1U && payload[0] >= RPC_COMPLETED && payload[0] <= RPC_FAILED);
    ++peer_count;
    last_peer_channel = channel;
    last_peer_result = result;
}

void CanLink_OnPeerStatus(uint8_t state, uint8_t fault, uint8_t busy,
                          uint8_t homed, uint8_t switches)
{
    (void)fault;
    assert(irq_mask == 1U && state <= BOARD_FAULT);
    assert((busy & ~RPC_SLAVE_MASK) == 0U && (homed & ~RPC_SLAVE_MASK) == 0U);
    assert((switches & ~RPC_SW_MASK_ALL) == 0U);
    ++peer_status_count;
}

static void reset_fixture(uint8_t board, bool has_peer)
{
    memset(&upstream, 0, sizeof(upstream));
    memset(&downstream, 0, sizeof(downstream));
    memset(tokens, 0, sizeof(tokens));
    memset(led, 0, sizeof(led));
    now = tx_count = command_count = stop_count = recover_count = peer_count = 0U;
    peer_status_count = 0U;
    local_board = board;
    down_generation = 12U;
    oscillator_ok = true;
    defer_recover = false;
    recovery_token = 0U;
    assert(CanLink_Init(board, &upstream, has_peer ? &downstream : NULL));
    assert(irq_mask == 0U && test_rtc.BKP18R == 0x46533035UL);
    assert((test_rcc.BDCR & 0x8300U) == 0x8200U);
    CanLink_Tick();
}

static bool inject(CAN_HandleTypeDef *bus, uint32_t id, bool extended, const uint8_t data[8])
{
    CAN_RxHeaderTypeDef header = {0};
    bool handled;
    header.StdId = extended ? 0U : id;
    header.ExtId = extended ? id : 0U;
    header.IDE = extended ? CAN_ID_EXT : CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    handled = CanLink_OnFrame(bus, &header, data);
    assert(irq_mask == 0U);
    return handled;
}

static const CapturedFrame *find_frame(unsigned start, CAN_HandleTypeDef *bus, uint32_t id,
                                        bool extended, uint8_t first_byte)
{
    unsigned index;
    for (index = start; index < tx_count; ++index) {
        const CapturedFrame *frame = &tx[index];
        if (frame->bus == bus && frame->header.IDE == (extended ? CAN_ID_EXT : CAN_ID_STD) &&
            (extended ? frame->header.ExtId : frame->header.StdId) == id &&
            frame->data[0] == first_byte) return frame;
    }
    return NULL;
}

static const CapturedFrame *up_reply(unsigned start, uint16_t sequence, RpcPhase phase)
{
    const CapturedFrame *frame = find_frame(start, &upstream,
                                            Rpc_Identifier(local_board, up_generation,
                                                           sequence, true), true, (uint8_t)phase);
    assert(frame != NULL);
    return frame;
}

static const CapturedFrame *down_request(unsigned start, uint8_t command)
{
    unsigned index;
    for (index = start; index < tx_count; ++index) {
        if (tx[index].bus == &downstream && tx[index].header.IDE == CAN_ID_EXT &&
            tx[index].data[0] == command) return &tx[index];
    }
    return NULL;
}

static uint8_t connect_upstream(uint32_t nonce)
{
    unsigned start = tx_count;
    uint8_t request[8] = {0};
    const CapturedFrame *frame;
    Cmd_WriteBe32(request, nonce);
    request[4] = RPC_VERSION;
    assert(inject(&upstream, RPC_HELLO_REQUEST | local_board, false, request));
    frame = find_frame(start, &upstream, RPC_HELLO_REPLY | local_board, false, request[0]);
    assert(frame != NULL && Cmd_ReadBe32(frame->data) == nonce);
    assert(frame->data[7] == RPC_VERSION && frame->data[4] != 0U);
    return frame->data[4];
}

static void connect_downstream(unsigned start)
{
    unsigned index;
    uint8_t response[8] = {0, 0, 0, 0, down_generation, BOARD_READY, 0, RPC_VERSION};
    for (index = start; index < tx_count; ++index) {
        if (tx[index].bus == &downstream && tx[index].header.IDE == CAN_ID_STD &&
            tx[index].header.StdId == (RPC_HELLO_REQUEST | RPC_BOARD_SLAVE)) break;
    }
    assert(index != tx_count);
    assert(Cmd_ReadBe32(tx[index].data) != 0U && tx[index].data[4] == RPC_VERSION);
    assert(tx[index].data[5] == 0U && tx[index].data[6] == 0U && tx[index].data[7] == 0U);
    memcpy(response, tx[index].data, 4U);
    assert(inject(&downstream, RPC_HELLO_REPLY | RPC_BOARD_SLAVE, false, response));
    assert(CanLink_PeerConnected());
}

static void send_up(uint16_t sequence, const uint8_t payload[8])
{
    assert(inject(&upstream, Rpc_Identifier(local_board, up_generation, sequence, false),
                  true, payload));
}

static void send_down(const CapturedFrame *request, const uint8_t payload[8])
{
    assert(request != NULL && request->bus == &downstream);
    assert(inject(&downstream, request->header.ExtId | RPC_REPLY_BIT, true, payload));
}

static void check_forwarding_and_status(void)
{
    const CapturedFrame *z, *grip, *frame;
    uint8_t heartbeat[8] = {CMD_HEARTBEAT};
    uint8_t peer_status[8] = {RPC_HEARTBEAT, BOARD_READY, 0, 0, RPC_MASK_Z, RPC_MASK_Z};
    uint8_t status[8] = {CMD_STATUS};
    uint8_t z_move[8] = {CMD_Z_MOVE_ABS, 0, 1, 2, 3};
    uint8_t grip_move[8] = {CMD_GRIP_ROTATE_REL, 0xFF, 0xFF, 0xE3, 0xE0};
    uint8_t grip_done[8] = {RPC_COMPLETED, CMD_GRIP_ROTATE_REL, 0, 0xFF, 0xFF, 0xE3, 0xE0};
    uint8_t z_done[8] = {RPC_COMPLETED, CMD_Z_MOVE_ABS, 0, 1, 2, 3, 1};
    uint8_t progress[8] = {RPC_PROGRESS, CMD_Z_MOVE_ABS, 30};
    uint8_t rejected[8] = {RPC_REJECTED, CMD_Z_MOVE_ABS, RPC_RANGE};
    unsigned start;
    reset_fixture(RPC_BOARD_MASTER, true);
    frame = find_frame(0U, &upstream, RPC_HELLO_REPLY | RPC_BOARD_MASTER, false, 0U);
    assert(frame != NULL && Cmd_ReadBe32(frame->data) == 0U && frame->data[7] == RPC_VERSION);
    up_generation = connect_upstream(0x12345678UL);
    assert(connect_upstream(0x12345678UL) == up_generation && stop_count == 0U);
    connect_downstream(0U);
    CanLink_SetLocalMasks(0U, RPC_MASK_X, RPC_MASK_X);
    assert(inject(&downstream, Rpc_Identifier(RPC_BOARD_SLAVE, down_generation, 0U, true),
                  true, peer_status));
    assert(peer_status_count == 2U);
    send_up(0U, heartbeat);
    frame = up_reply(0U, 0U, RPC_HEARTBEAT);
    assert(frame->data[1] == BOARD_READY && frame->data[2] == 0U && frame->data[3] == 0U);
    assert(frame->data[4] == (RPC_MASK_X | RPC_MASK_Z) && frame->data[5] == frame->data[4]);
    assert(frame->data[6] == 1U && frame->data[7] == 0U);

    upstream.blocked = true;
    start = tx_count;
    send_up(1U, z_move);
    send_up(2U, grip_move);
    z = down_request(start, CMD_Z_MOVE_ABS);
    grip = down_request(start, CMD_GRIP_ROTATE_REL);
    assert(z != NULL && grip != NULL && z->header.ExtId != grip->header.ExtId);
    assert(memcmp(z->data, z_move, 8U) == 0 && memcmp(grip->data, grip_move, 8U) == 0);
    assert(tx_count == start + 2U && command_count == 0U);
    assert(CanLink_PeerBusyMask() == (RPC_MASK_Z | RPC_MASK_GRIP));
    upstream.blocked = false;
    CanLink_Tick();
    assert(up_reply(start, 1U, RPC_ACCEPTED)->data[1] == CMD_Z_MOVE_ABS);
    assert(up_reply(start, 2U, RPC_ACCEPTED)->data[1] == CMD_GRIP_ROTATE_REL);
    send_up(3U, status);
    frame = up_reply(start, 3U, RPC_COMPLETED);
    assert(frame->data[1] == CMD_STATUS && frame->data[2] == BOARD_BUSY && frame->data[3] == 0U);
    assert(frame->data[4] == (RPC_MASK_Z | RPC_MASK_GRIP));
    assert(frame->data[5] == (RPC_MASK_X | RPC_MASK_Z) && frame->data[6] == frame->data[5]);
    assert(frame->data[7] == 1U);
    assert(inject(&downstream, (grip->header.ExtId | RPC_REPLY_BIT) ^ 0x10U, true, grip_done));
    assert(peer_count == 0U);
    send_down(grip, grip_done);
    assert(last_peer_channel == RPC_CH_GRIP && last_peer_result == RPC_OK);
    assert(memcmp(up_reply(start, 2U, RPC_COMPLETED)->data, grip_done, 8U) == 0);
    assert(CanLink_PeerBusyMask() == RPC_MASK_Z);
    send_down(z, z_done);
    assert(peer_count == 2U && last_peer_channel == RPC_CH_Z);
    assert(memcmp(up_reply(start, 1U, RPC_COMPLETED)->data, z_done, 8U) == 0);
    assert(CanLink_PeerBusyMask() == 0U);
    start = tx_count;
    send_up(2U, grip_move);
    assert(memcmp(up_reply(start, 2U, RPC_COMPLETED)->data, grip_done, 8U) == 0);
    assert(down_request(start, CMD_GRIP_ROTATE_REL) == NULL);

    downstream.blocked = true;
    send_up(4U, z_move);
    send_up(5U, status);
    assert(up_reply(start, 4U, RPC_ACCEPTED)->data[1] == CMD_Z_MOVE_ABS);
    assert(up_reply(start, 5U, RPC_COMPLETED)->data[4] == RPC_MASK_Z);
    assert(down_request(start, CMD_Z_MOVE_ABS) == NULL);
    downstream.blocked = false;
    CanLink_Tick();
    z = down_request(start, CMD_Z_MOVE_ABS);
    assert(z != NULL);
    send_down(z, progress);
    assert(up_reply(start, 4U, RPC_PROGRESS)->data[2] == 30U);
    send_down(z, rejected);
    assert(up_reply(start, 4U, RPC_REJECTED)->data[2] == RPC_RANGE);
}

static void check_stop_and_recover(void)
{
    const CapturedFrame *frame, *grip, *stop;
    uint8_t z_move[8] = {CMD_Z_MOVE_REL, 0, 0, 2, 3};
    uint8_t grip_move[8] = {CMD_GRIP_CLAMP};
    uint8_t x_move[8] = {CMD_X_MOVE_REL};
    uint8_t x_done[8] = {RPC_COMPLETED, CMD_X_MOVE_REL, 0, 0, 0, 3, 1};
    uint8_t stop_z[8] = {CMD_STOP, RPC_MASK_Z};
    uint8_t stop_all[8] = {CMD_STOP};
    uint8_t recover[8] = {CMD_RECOVER};
    uint8_t stop_done[8] = {RPC_COMPLETED, CMD_STOP, RPC_MASK_Z, BOARD_BUSY};
    uint8_t grip_done[8] = {RPC_COMPLETED, CMD_GRIP_CLAMP};
    uint8_t recovered[8] = {RPC_COMPLETED, CMD_RECOVER, BOARD_READY};
    uint32_t old_token;
    uint16_t downstream_seq;
    unsigned start;
    reset_fixture(RPC_BOARD_MASTER, true);
    up_generation = connect_upstream(0x11223344UL);
    connect_downstream(0U);
    CanLink_SetLocalMasks(0U, RPC_MASK_X, 0U);

    downstream.hold = true;
    start = tx_count;
    send_up(1U, z_move);
    send_up(2U, grip_move);
    assert(down_request(start, CMD_Z_MOVE_REL) != NULL);
    assert(down_request(start, CMD_GRIP_CLAMP) == NULL);
    send_up(3U, stop_z);
    assert(downstream.aborts == 1U && stopped_mask == RPC_MASK_Z && stop_reason == 0U);
    assert(up_reply(start, 1U, RPC_FAILED)->data[2] == RPC_CANCELLED);
    assert(up_reply(start, 3U, RPC_COMPLETED)->data[2] == RPC_MASK_Z);
    assert(CanLink_PeerBusyMask() == RPC_MASK_GRIP);
    grip = down_request(start, CMD_GRIP_CLAMP);
    assert(grip != NULL && down_request(start, CMD_STOP) == NULL);
    downstream.hold = false;
    downstream.pending = 0U;
    CanLink_Tick();
    stop = down_request(start, CMD_STOP);
    assert(stop != NULL && stop->data[1] == RPC_MASK_Z);
    stop_done[2] = RPC_MASK_Y;
    send_down(stop, stop_done);
    assert(CanLink_PeerRequest(RPC_CH_Z, z_move, &downstream_seq) == RPC_BUSY);
    now = RPC_HEARTBEAT_MS;
    CanLink_Tick();
    assert(down_request(start, CMD_HEARTBEAT) == NULL);
    stop_done[2] = RPC_MASK_Z;
    send_down(stop, stop_done);
    send_down(grip, grip_done);
    assert(up_reply(start, 2U, RPC_COMPLETED)->data[1] == CMD_GRIP_CLAMP);

    downstream.hold = true;
    now = 2U * RPC_HEARTBEAT_MS;
    CanLink_Tick();
    assert(downstream.pending != 0U);
    start = tx_count;
    send_up(4U, z_move);
    send_up(5U, x_move);
    old_token = tokens[RPC_CH_X];
    send_up(6U, stop_all);
    assert(stopped_mask == RPC_BUSY_MASK_ALL && stop_count == 2U && state_at_stop == BOARD_STOPPING);
    assert(up_reply(start, 4U, RPC_FAILED)->data[2] == RPC_CANCELLED);
    assert(up_reply(start, 5U, RPC_FAILED)->data[2] == RPC_CANCELLED);
    frame = up_reply(start, 6U, RPC_COMPLETED);
    assert(frame->data[2] == 0U && frame->data[3] == BOARD_STOPPED);
    stop = down_request(start, CMD_STOP);
    assert(stop != NULL && stop->data[1] == 0U);
    assert(downstream.aborts == 2U && down_request(start, CMD_Z_MOVE_REL) == NULL);
    send_up(7U, x_move);
    assert(up_reply(start, 7U, RPC_REJECTED)->data[2] == RPC_FAULT_LOCKED);
    stop_done[2] = 0U;
    stop_done[3] = BOARD_STOPPED;
    downstream.hold = false;
    downstream.pending = 0U;
    send_down(stop, stop_done);

    send_up(8U, recover);
    assert(up_reply(start, 8U, RPC_ACCEPTED)->data[1] == CMD_RECOVER && recover_count == 0U);
    assert(down_request(start, CMD_RECOVER) != NULL);
    send_down(down_request(start, CMD_RECOVER), recovered);
    assert(recover_count == 1U && up_reply(start, 8U, RPC_COMPLETED)->data[2] == BOARD_READY);
    send_up(9U, x_move);
    assert(!CanLink_PublishChannel(RPC_CH_X, old_token, x_done, RPC_COMPLETED));
    assert(CanLink_PublishChannel(RPC_CH_X, tokens[RPC_CH_X], x_done, RPC_COMPLETED));
    assert(memcmp(up_reply(start, 9U, RPC_COMPLETED)->data, x_done, 8U) == 0);
}

static void check_timeout_and_direct_requests(void)
{
    uint16_t y_seq, z_seq, grip_seq;
    uint8_t y[8] = {CMD_Y_MOVE_REL};
    uint8_t z[8] = {CMD_Z_MOVE_REL};
    uint8_t grip[8] = {CMD_GRIP_INIT};
    uint8_t x[8] = {CMD_X_MOVE_REL};
    uint8_t accept[8] = {RPC_ACCEPTED, CMD_Y_MOVE_REL};
    uint8_t heartbeat[8] = {CMD_HEARTBEAT};
    const CapturedFrame *frame;
    unsigned start;
    reset_fixture(RPC_BOARD_MASTER, true);
    up_generation = connect_upstream(0x78563412UL);
    connect_downstream(0U);
    assert(CanLink_PeerRequest(RPC_CH_Y, y, &y_seq) == RPC_OK);
    assert(CanLink_PeerRequest(RPC_CH_Z, z, &z_seq) == RPC_OK);
    assert(CanLink_PeerRequest(RPC_CH_GRIP, grip, &grip_seq) == RPC_OK);
    assert(y_seq != z_seq && z_seq != grip_seq);
    assert(CanLink_PeerBusyMask() == (RPC_MASK_Y | RPC_MASK_Z | RPC_MASK_GRIP));
    send_down(down_request(0U, CMD_Y_MOVE_REL), accept);
    accept[1] = CMD_Z_MOVE_REL;
    send_down(down_request(0U, CMD_Z_MOVE_REL), accept);
    accept[1] = CMD_GRIP_INIT;
    send_down(down_request(0U, CMD_GRIP_INIT), accept);
    send_up(1U, x);
    now = 1999U;
    send_up(0U, heartbeat);
    CanLink_Tick();
    assert(CanLink_PeerConnected() && stop_count == 0U);
    start = tx_count;
    now = 2000U;
    CanLink_Tick();
    assert(!CanLink_PeerConnected() && CanLink_PeerBusyMask() == 0U);
    assert((uint8_t)test_rtc.BKP19R == up_generation);
    assert(stop_count == 1U && stopped_mask == RPC_BUSY_MASK_ALL && stop_reason == RPC_TIMEOUT);
    assert(state_at_stop == BOARD_FAULT);
    assert(last_peer_result == RPC_TIMEOUT && peer_count == 4U);
    assert(up_reply(start, 1U, RPC_FAILED)->data[2] == RPC_TIMEOUT);
    assert(down_request(start, CMD_STOP) != NULL);
    send_up(0U, heartbeat);
    frame = up_reply(start, 0U, RPC_HEARTBEAT);
    assert(frame->data[1] == BOARD_FAULT && frame->data[2] == RPC_TIMEOUT && frame->data[6] == 0U);
    start = tx_count;
    now = 2250U;
    CanLink_Tick();
    ++down_generation;
    connect_downstream(start);
    assert(down_request(start, CMD_STOP) != NULL);
}

static void check_local_commands_and_session(void)
{
    uint8_t absolute[8] = {CMD_X_MOVE_ABS};
    uint8_t get_pos[8] = {CMD_X_GET_POS};
    uint8_t version[8] = {CMD_VERSION};
    uint8_t release[8] = {CMD_RELEASE};
    uint8_t recover[8] = {CMD_RECOVER};
    uint8_t fault[8] = {CMD_FAULT_STOP, RPC_DRIVE_ERROR};
    uint8_t led_request[8] = {CMD_LED_SET, 1, 255, 25, 86, 21};
    uint8_t expected_led[8] = {RPC_COMPLETED, CMD_LED_SET, 1, 85, 25, 85, 21, 0};
    uint8_t expected_version[8] = {RPC_COMPLETED, CMD_VERSION, 5, 0, 0, RPC_BOARD_MASTER,
                                   RPC_VERSION, 0};
    uint8_t old_generation;
    unsigned start;
    BoardState state;
    reset_fixture(RPC_BOARD_MASTER, false);
    up_generation = connect_upstream(0x12345678UL);
    send_up(1U, absolute);
    assert(up_reply(0U, 1U, RPC_REJECTED)->data[2] == RPC_NOT_READY);
    send_up(2U, get_pos);
    assert(up_reply(0U, 2U, RPC_COMPLETED)->data[6] == (CMD_POS_HOMED | CMD_POS_SW));
    send_up(3U, fault);
    assert(up_reply(0U, 3U, RPC_COMPLETED)->data[2] == RPC_DRIVE_ERROR);
    assert(up_reply(0U, 3U, RPC_COMPLETED)->data[3] == BOARD_FAULT);
    send_up(4U, get_pos);
    assert(up_reply(0U, 4U, RPC_COMPLETED)->data[1] == CMD_X_GET_POS);
    send_up(5U, version);
    assert(memcmp(up_reply(0U, 5U, RPC_COMPLETED)->data, expected_version, 8U) == 0);
    send_up(6U, led_request);
    assert(led[2] == 85U && led[3] == 25U && led[4] == 85U);
    assert(memcmp(up_reply(0U, 6U, RPC_COMPLETED)->data, expected_led, 8U) == 0);
    send_up(7U, recover);
    assert(up_reply(0U, 7U, RPC_COMPLETED)->data[2] == BOARD_READY);
    send_up(8U, release);
    start = tx_count;
    send_up(8U, release);
    assert(up_reply(start, 8U, RPC_COMPLETED)->data[1] == CMD_RELEASE);
    start = tx_count;
    send_up(9U, absolute);
    assert(tx_count == start);
    now = 2000U;
    CanLink_Tick();
    assert(stop_count == 1U);
    old_generation = up_generation;
    up_generation = connect_upstream(0x12345679UL);
    assert(up_generation != old_generation);
    CanLink_GetBoardState(&state);
    assert(state.state == BOARD_READY && state.homed_mask == RPC_MASK_X);
    start = tx_count;
    assert(inject(&upstream, Rpc_Identifier(local_board, old_generation, 9U, false), true, absolute));
    assert(up_reply(start, 9U, RPC_REJECTED)->data[2] == RPC_STALE);

    old_generation = up_generation;
    assert(CanLink_Init(RPC_BOARD_MASTER, &upstream, NULL));
    up_generation = connect_upstream(0x1234567AUL);
    assert(up_generation != old_generation);
    test_rtc.BKP19R = (test_rtc.BKP19R & 0xFFFFFF00UL) | 255U;
    assert(CanLink_Init(RPC_BOARD_MASTER, &upstream, NULL));
    assert(connect_upstream(0x1234567BUL) == 1U);
}

static void check_slave_watchdog(void)
{
    uint8_t move[8] = {CMD_Y_MOVE_REL};
    uint8_t heartbeat[8] = {CMD_HEARTBEAT};
    uint8_t completed[8] = {RPC_COMPLETED, CMD_Y_MOVE_REL};
    unsigned start;
    reset_fixture(RPC_BOARD_SLAVE, false);
    up_generation = connect_upstream(0x12345678UL);
    assert(!CanLink_PeerConnected());
    send_up(1U, move);
    assert(up_reply(0U, 1U, RPC_ACCEPTED)->data[3] == BOARD_BUSY);
    now = 1999U;
    CanLink_Tick();
    assert(stop_count == 0U);
    start = tx_count;
    now = 2000U;
    send_up(0U, heartbeat);
    assert(stop_count == 1U && stop_reason == RPC_TIMEOUT);
    assert(up_reply(start, 1U, RPC_FAILED)->data[2] == RPC_TIMEOUT);
    assert(!CanLink_PublishChannel(RPC_CH_Y, tokens[RPC_CH_Y], completed, RPC_COMPLETED));
    now = 2001U;
    CanLink_Tick();
    assert(stop_count == 1U);
}

static void check_deferred_recovery(void)
{
    const uint8_t stop[8] = {CMD_STOP};
    const uint8_t recover[8] = {CMD_RECOVER};
    const uint8_t move[8] = {CMD_X_MOVE_REL};
    const uint8_t status[8] = {CMD_STATUS};
    const uint8_t peer_recovered[8] = {RPC_COMPLETED, CMD_RECOVER, BOARD_READY};
    const CapturedFrame *peer_request;
    uint32_t cancelled;
    unsigned start;

    reset_fixture(RPC_BOARD_SLAVE, false);
    up_generation = connect_upstream(0x12345678UL);
    defer_recover = true;
    send_up(1U, stop);
    send_up(2U, recover);
    assert(up_reply(0U, 2U, RPC_ACCEPTED)->data[3] == BOARD_STOPPED);
    cancelled = recovery_token;
    send_up(2U, recover);
    assert(recover_count == 1U);
    send_up(3U, recover);
    assert(up_reply(0U, 3U, RPC_REJECTED)->data[2] == RPC_BUSY);
    send_up(4U, stop);
    assert(up_reply(0U, 2U, RPC_FAILED)->data[2] == RPC_CANCELLED);
    assert(!CanLink_PublishRecovery(cancelled, RPC_OK));

    send_up(5U, recover);
    assert(CanLink_PublishRecovery(recovery_token, RPC_DRIVE_ERROR));
    assert(up_reply(0U, 5U, RPC_FAILED)->data[2] == RPC_DRIVE_ERROR);
    assert(up_reply(0U, 5U, RPC_FAILED)->data[3] == BOARD_FAULT);
    send_up(6U, recover);
    assert(CanLink_PublishRecovery(recovery_token, RPC_OK));
    assert(up_reply(0U, 6U, RPC_COMPLETED)->data[2] == BOARD_READY);

    reset_fixture(RPC_BOARD_MASTER, true);
    up_generation = connect_upstream(0x12345678UL);
    connect_downstream(0U);
    defer_recover = true;
    start = tx_count;
    send_up(1U, recover);
    peer_request = down_request(start, CMD_RECOVER);
    assert(peer_request != NULL && recover_count == 0U);
    assert(up_reply(start, 1U, RPC_ACCEPTED)->data[1] == CMD_RECOVER);
    send_up(2U, move);
    assert(up_reply(start, 2U, RPC_REJECTED)->data[2] == RPC_BUSY);
    start = tx_count;
    send_down(peer_request, peer_recovered);
    assert(recover_count == 1U && tx_count == start);
    send_up(3U, status);
    assert(up_reply(start, 3U, RPC_COMPLETED)->data[1] == CMD_STATUS);
    assert(CanLink_PublishRecovery(recovery_token, RPC_OK));
    assert(up_reply(start, 1U, RPC_COMPLETED)->data[2] == BOARD_READY);
    assert(!CanLink_PublishRecovery(recovery_token, RPC_OK));
}

static void check_recovery_cutoff(void)
{
    const uint8_t recover[8] = {CMD_RECOVER};
    const uint8_t stop_x[8] = {CMD_STOP, RPC_MASK_X};
    const uint8_t accepted[8] = {RPC_ACCEPTED, CMD_RECOVER};
    const uint8_t recovered[8] = {RPC_COMPLETED, CMD_RECOVER, BOARD_READY};
    const uint8_t stopped[8] = {RPC_COMPLETED, CMD_STOP, 0U, BOARD_STOPPED};
    const uint8_t heartbeat[8] = {CMD_HEARTBEAT};
    const uint8_t alive[8] = {RPC_HEARTBEAT, BOARD_STOPPED};
    const CapturedFrame *peer_recover;
    unsigned start;
    uint32_t cancelled;

    reset_fixture(RPC_BOARD_MASTER, true);
    up_generation = connect_upstream(0x12345678UL);
    send_up(1U, recover);
    assert(up_reply(0U, 1U, RPC_REJECTED)->data[2] == RPC_NOT_READY);
    connect_downstream(0U);
    send_up(2U, recover);
    peer_recover = down_request(0U, CMD_RECOVER);
    send_down(peer_recover, accepted);
    for (now = RPC_HEARTBEAT_MS; now < RPC_RECOVERY_TIMEOUT_MS; now += RPC_HEARTBEAT_MS) {
        assert(inject(&downstream, Rpc_Identifier(RPC_BOARD_SLAVE, down_generation, 0U, true),
                      true, alive));
        send_up(0U, heartbeat);
        CanLink_Tick();
    }
    assert(stop_count == 0U && CanLink_PeerConnected());
    start = tx_count;
    CanLink_Tick();
    assert(up_reply(start, 2U, RPC_FAILED)->data[2] == RPC_TIMEOUT);
    assert(stop_count == 1U && stopped_mask == RPC_BUSY_MASK_ALL && state_at_stop == BOARD_FAULT);
    send_down(peer_recover, recovered);
    assert(recover_count == 0U);
    send_down(down_request(start, CMD_STOP), stopped);

    start = tx_count;
    send_up(3U, recover);
    peer_recover = down_request(start, CMD_RECOVER);
    assert(peer_recover != NULL);
    send_up(4U, stop_x);
    assert(stopped_mask == RPC_BUSY_MASK_ALL && down_request(start, CMD_STOP)->data[1] == 0U);
    assert(up_reply(start, 3U, RPC_FAILED)->data[2] == RPC_CANCELLED);
    assert(up_reply(start, 4U, RPC_COMPLETED)->data[2] == RPC_MASK_X);
    send_down(peer_recover, recovered);
    assert(recover_count == 0U);
    send_down(down_request(start, CMD_STOP), stopped);

    defer_recover = true;
    start = tx_count;
    send_up(5U, recover);
    send_down(down_request(start, CMD_RECOVER), recovered);
    cancelled = recovery_token;
    send_up(6U, stop_x);
    assert(stopped_mask == RPC_BUSY_MASK_ALL && down_request(start, CMD_STOP)->data[1] == 0U);
    assert(up_reply(start, 5U, RPC_FAILED)->data[2] == RPC_CANCELLED);
    assert(!CanLink_PublishRecovery(cancelled, RPC_OK));

    reset_fixture(RPC_BOARD_SLAVE, false);
    up_generation = connect_upstream(0x12345678UL);
    defer_recover = true;
    send_up(1U, recover);
    cancelled = recovery_token;
    for (now = RPC_HEARTBEAT_MS; now < RPC_RECOVERY_TIMEOUT_MS; now += RPC_HEARTBEAT_MS)
        send_up(0U, heartbeat);
    start = tx_count;
    CanLink_Tick();
    assert(up_reply(start, 1U, RPC_FAILED)->data[2] == RPC_TIMEOUT);
    assert(stopped_mask == RPC_BUSY_MASK_ALL && state_at_stop == BOARD_FAULT);
    assert(!CanLink_PublishRecovery(cancelled, RPC_OK));
    send_up(2U, recover);
    assert(CanLink_PublishRecovery(recovery_token, RPC_OK));
    assert(up_reply(start, 2U, RPC_COMPLETED)->data[2] == BOARD_READY);
}

int main(void)
{
    check_forwarding_and_status();
    check_stop_and_recover();
    check_timeout_and_direct_requests();
    check_local_commands_and_session();
    check_slave_watchdog();
    check_deferred_recovery();
    check_recovery_cutoff();
    test_rcc.BDCR = 0U;
    oscillator_ok = false;
    assert(!CanLink_Init(RPC_BOARD_MASTER, &upstream, &downstream));
    return 0;
}
