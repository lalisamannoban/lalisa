#include "can_link.h"
#include "../protocol/client.h"
#include <string.h>

#define TX_CAPACITY 32U
#define TX_PERIODIC_LIMIT (TX_CAPACITY - 4U)
#define RTC_SESSION_MAGIC 0x46533035UL
#define RTC_NONCE_MASK 0x00FFFFFFUL

typedef struct {
    CAN_HandleTypeDef *can;
    uint32_t identifier;
    bool extended;
    uint8_t payload[RPC_PAYLOAD_SIZE];
} TxFrame;

static RpcServer server;
static RpcClient peer;
static BoardState board_state;
static CAN_HandleTypeDef *upstream_bus;
static CAN_HandleTypeDef *downstream_bus;
static TxFrame tx_queue[TX_CAPACITY];
static unsigned tx_head, tx_count;
static TxFrame down_in_flight;
static uint32_t down_mailbox;
static uint16_t peer_route[RPC_CH_CONTROL + 1U];
static uint32_t last_periodic;
static uint16_t released_sequence;
static uint8_t local_busy, local_homed, local_switches;
static uint8_t peer_busy, peer_homed, peer_switches, peer_stop_mask;
static bool ready, overflow, peer_stop_needed;
static bool in_recover_callback;
static uint32_t recovery_token, recovery_started;

static uint32_t lock(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}

static void unlock(uint32_t mask)
{
    __set_PRIMASK(mask);
}

static bool initialize_backup_clock(void)
{
    uint32_t source;
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    source = __HAL_RCC_GET_RTC_SOURCE();
    if (source == 0U || source == RCC_RTCCLKSOURCE_LSI) {
        RCC_OscInitTypeDef oscillator = {0};
        oscillator.OscillatorType = RCC_OSCILLATORTYPE_LSI;
        oscillator.LSIState = RCC_LSI_ON;
        if (HAL_RCC_OscConfig(&oscillator) != HAL_OK) return false;
        if (source == 0U) __HAL_RCC_RTC_CONFIG(RCC_RTCCLKSOURCE_LSI);
    }
    __HAL_RCC_RTC_ENABLE();
    return true;
}

static uint32_t advance_session(bool advance_generation, bool advance_nonce)
{
    uint32_t nonce, stored;
    uint8_t generation;
    if (RTC->BKP18R != RTC_SESSION_MAGIC) {
        RTC->BKP19R = 0U;
        RTC->BKP18R = RTC_SESSION_MAGIC;
        if (RTC->BKP18R != RTC_SESSION_MAGIC || RTC->BKP19R != 0U) return 0U;
    }
    /* BKP19R[7:0] tracks this board's generation. Peer reconnects advance
     * only the nonce counter in BKP19R[31:8]. Both skip zero. */
    stored = RTC->BKP19R;
    generation = (uint8_t)stored;
    nonce = stored >> 8;
    if (advance_generation) generation = generation == 255U ? 1U : (uint8_t)(generation + 1U);
    if (advance_nonce) nonce = nonce == RTC_NONCE_MASK ? 1U : nonce + 1U;
    stored = (nonce << 8) | generation;
    RTC->BKP19R = stored;
    return RTC->BKP19R == stored ? stored : 0U;
}

static uint16_t frame_sequence(uint32_t identifier)
{
    return (uint16_t)((identifier >> 12) & RPC_SEQUENCE_MASK);
}

static uint8_t effective_mask(uint8_t mask)
{
    return mask == 0U ? (uint8_t)RPC_BUSY_MASK_ALL : mask;
}

static uint8_t peer_busy_mask(void)
{
    return (uint8_t)((peer_busy | RpcClient_BusyMask(&peer)) & RPC_SLAVE_MASK);
}

static void refresh_state(void)
{
    BoardState_SetBusyMask(&board_state, (uint8_t)(local_busy | Rpc_BusyMask(&server) |
                                                  peer_busy_mask()));
    BoardState_SetHomedMask(&board_state, (uint8_t)(local_homed | peer_homed));
    BoardState_SetSwitchMask(&board_state, (uint8_t)(local_switches | peer_switches));
    board_state.slave_online = peer.connected;
    server.state = (uint8_t)board_state.state;
    server.fault = board_state.fault;
}

static void push_frame(const TxFrame *frame)
{
    tx_queue[(tx_head + tx_count) % TX_CAPACITY] = *frame;
    ++tx_count;
}

static TxFrame pop_frame(void)
{
    TxFrame frame = tx_queue[tx_head];
    tx_head = (tx_head + 1U) % TX_CAPACITY;
    --tx_count;
    return frame;
}

static TxFrame *queued_frame(CAN_HandleTypeDef *can, uint32_t identifier, bool extended)
{
    unsigned offset;
    for (offset = 0; offset < tx_count; ++offset) {
        TxFrame *frame = &tx_queue[(tx_head + offset) % TX_CAPACITY];
        if (frame->can == can && frame->identifier == identifier && frame->extended == extended)
            return frame;
    }
    return NULL;
}

static bool enqueue(CAN_HandleTypeDef *can, uint32_t identifier, bool extended,
                     const uint8_t payload[RPC_PAYLOAD_SIZE])
{
    TxFrame frame;
    if (can == NULL || tx_count == TX_CAPACITY) return false;
    frame.can = can;
    frame.identifier = identifier;
    frame.extended = extended;
    memcpy(frame.payload, payload, RPC_PAYLOAD_SIZE);
    push_frame(&frame);
    return true;
}

static void enqueue_periodic(CAN_HandleTypeDef *can, uint32_t identifier, bool extended,
                              const uint8_t payload[RPC_PAYLOAD_SIZE])
{
    TxFrame *queued = queued_frame(can, identifier, extended);
    if (queued != NULL) {
        if (extended) memcpy(queued->payload, payload, RPC_PAYLOAD_SIZE);
    } else if (tx_count < TX_PERIODIC_LIMIT) {
        (void)enqueue(can, identifier, extended, payload);
    }
}

static bool frame_current(const TxFrame *frame)
{
    uint16_t sequence;
    unsigned slot;
    if (frame->can != downstream_bus) {
        if (!frame->extended && Cmd_ReadBe32(frame->payload) == 0U)
            return !server.connected || server.timeout_reported || released_sequence != 0U;
        if (frame->extended && frame_sequence(frame->identifier) == 0U)
            return server.connected && !server.timeout_reported && released_sequence == 0U &&
                   ((frame->identifier >> 4) & 0xFFU) == server.generation;
        return true;
    }
    if (!frame->extended)
        return !peer.connected && Cmd_ReadBe32(frame->payload) == peer.nonce;
    if (!peer.connected || ((frame->identifier >> 4) & 0xFFU) != peer.generation)
        return false;
    sequence = frame_sequence(frame->identifier);
    if (sequence == 0U) return !peer.requests[RPC_CLIENT_STOP_SLOT].pending;
    slot = Cmd_IsStop(frame->payload[0]) ? RPC_CLIENT_STOP_SLOT :
           (unsigned)Cmd_ChannelOf(frame->payload[0]);
    return peer.requests[slot].pending && peer.requests[slot].sequence == sequence;
}

static void prune_tx(void)
{
    unsigned remaining = tx_count;
    while (remaining-- != 0U) {
        TxFrame frame = pop_frame();
        if (frame_current(&frame)) push_frame(&frame);
    }
}

static void flush(void)
{
    unsigned remaining = tx_count;
    bool up_blocked = false;
    bool down_blocked = false;
    while (remaining-- != 0U) {
        TxFrame frame = pop_frame();
        bool *blocked;
        CAN_TxHeaderTypeDef header = {0};
        uint32_t mailbox;
        if (!frame_current(&frame)) continue;
        blocked = frame.can == downstream_bus ? &down_blocked : &up_blocked;
        /* Keep downstream first transmissions in sequence order even when
         * bxCAN arbitrates mailboxes by identifier at sequence wrap. */
        if (frame.can == downstream_bus && down_mailbox != 0U &&
            HAL_CAN_IsTxMessagePending(downstream_bus, down_mailbox) != 0U)
            *blocked = true;
        if (!*blocked && HAL_CAN_GetTxMailboxesFreeLevel(frame.can) != 0U) {
            header.IDE = frame.extended ? CAN_ID_EXT : CAN_ID_STD;
            header.ExtId = frame.extended ? frame.identifier : 0U;
            header.StdId = frame.extended ? 0U : frame.identifier;
            header.RTR = CAN_RTR_DATA;
            header.DLC = RPC_PAYLOAD_SIZE;
            if (HAL_CAN_AddTxMessage(frame.can, &header, frame.payload, &mailbox) == HAL_OK) {
                if (frame.can == downstream_bus) {
                    down_mailbox = mailbox;
                    down_in_flight = frame;
                }
                continue;
            }
        }
        *blocked = true;
        push_frame(&frame);
    }
}

static void reply(uint16_t sequence, const uint8_t payload[RPC_PAYLOAD_SIZE])
{
    uint32_t identifier = Rpc_Identifier(server.board, server.generation, sequence, true);
    if (sequence == 0U) {
        enqueue_periodic(upstream_bus, identifier, true, payload);
    } else if (tx_count >= TX_CAPACITY - 1U || !enqueue(upstream_bus, identifier, true, payload)) {
        /* Keep one entry available for an emergency downstream stop. */
        overflow = true;
    }
}

static void hello_reply(uint32_t nonce)
{
    uint8_t data[RPC_PAYLOAD_SIZE] = {0};
    Cmd_WriteBe32(data, nonce);
    data[4] = server.generation;
    data[5] = server.state;
    data[6] = server.fault;
    data[7] = RPC_VERSION;
    if (nonce == 0U)
        enqueue_periodic(upstream_bus, RPC_HELLO_REPLY | server.board, false, data);
    else if (tx_count < TX_CAPACITY - 1U)
        (void)enqueue(upstream_bus, RPC_HELLO_REPLY | server.board, false, data);
}

bool CanLink_Init(uint8_t board, CAN_HandleTypeDef *upstream, CAN_HandleTypeDef *downstream)
{
    uint32_t count = 0U;
    uint32_t mask, now;
    ready = false;
    if (upstream != NULL && upstream != downstream &&
        (board == RPC_BOARD_MASTER || (board == RPC_BOARD_SLAVE && downstream == NULL)) &&
        initialize_backup_clock())
        count = advance_session(true, true);
    now = HAL_GetTick();
    mask = lock();

    upstream_bus = upstream;
    downstream_bus = downstream;
    tx_head = 0U;
    tx_count = 0U;
    down_mailbox = 0U;
    last_periodic = now - RPC_HEARTBEAT_MS;
    released_sequence = 0U;
    local_busy = local_homed = local_switches = 0U;
    peer_busy = peer_homed = peer_switches = peer_stop_mask = 0U;
    peer_stop_needed = overflow = in_recover_callback = false;
    recovery_token = recovery_started = 0U;
    memset(peer_route, 0, sizeof(peer_route));
    BoardState_Init(&board_state);
    Rpc_Init(&server, board, (uint8_t)count, now);
    RpcClient_Init(&peer, RPC_BOARD_SLAVE, count >> 8, now);
    ready = count != 0U;
    if (!ready) {
        BoardState_LatchFault(&board_state, RPC_NOT_READY);
        refresh_state();
    }
    unlock(mask);
    return ready;
}

static RpcResult peer_request(RpcChannel channel, const uint8_t payload[RPC_PAYLOAD_SIZE],
                              uint16_t *sequence)
{
    uint32_t identifier;
    unsigned slot;
    RpcResult result;
    bool stop = Cmd_IsStop(payload[0]);
    if (!peer.connected) return RPC_NOT_READY;
    if (Cmd_IsMotionChannel(channel) && (peer_stop_mask & (1U << channel)) != 0U &&
        payload[0] != CMD_Y_GET_POS && payload[0] != CMD_Z_GET_POS) return RPC_BUSY;
    if (payload[0] == CMD_RECOVER && peer.requests[RPC_CLIENT_STOP_SLOT].pending)
        return RPC_BUSY;
    if (tx_count >= (stop ? TX_CAPACITY : TX_PERIODIC_LIMIT)) return RPC_BUSY;
    result = RpcClient_Request(&peer, channel, payload, HAL_GetTick(), &identifier);
    if (result != RPC_OK) return result;
    if (!enqueue(downstream_bus, identifier, true, payload)) {
        slot = stop ? RPC_CLIENT_STOP_SLOT : (unsigned)channel;
        peer.requests[slot].pending = false;
        return RPC_BUSY;
    }
    *sequence = frame_sequence(identifier);
    return RPC_OK;
}

RpcResult CanLink_PeerRequest(RpcChannel channel, const uint8_t payload[RPC_PAYLOAD_SIZE],
                              uint16_t *downstream_sequence)
{
    uint32_t mask = lock();
    RpcResult result;
    if ((!Cmd_IsSlaveCommand(payload[0]) && payload[0] != CMD_STATUS &&
         payload[0] != CMD_RECOVER) || channel != Cmd_ChannelOf(payload[0])) {
        result = RPC_BAD_COMMAND;
    } else {
        result = ready ? BoardState_CheckCommand(&board_state, payload[0]) : RPC_NOT_READY;
        if (result == RPC_OK) result = peer_request(channel, payload, downstream_sequence);
        refresh_state();
        flush();
    }
    unlock(mask);
    return result;
}

static void cancel_upstream(RpcChannel channel, RpcResult reason)
{
    uint8_t response[RPC_PAYLOAD_SIZE];
    uint16_t sequence;
    peer_route[channel] = 0U;
    if (Rpc_CancelChannel(&server, channel, reason, &sequence, response))
        reply(sequence, response);
}

static void cancel_peer_slot(unsigned slot, RpcResult result)
{
    RpcPending *request = &peer.requests[slot];
    RpcChannel channel = slot == RPC_CLIENT_STOP_SLOT ? RPC_CH_CONTROL : (RpcChannel)slot;
    uint8_t response[RPC_PAYLOAD_SIZE] = {RPC_FAILED, request->payload[0], (uint8_t)result,
                                          server.state, server.fault};
    if (!request->pending) return;
    request->pending = false;
    if (slot != RPC_CLIENT_STOP_SLOT && peer_route[channel] == request->sequence)
        cancel_upstream(channel, result);
    CanLink_OnPeerCompleted(channel, response, result);
}

static RpcResult stop_peer(uint8_t wire_mask, uint8_t reason, RpcResult result)
{
    uint8_t mask = effective_mask(wire_mask);
    uint8_t payload[RPC_PAYLOAD_SIZE] = {CMD_STOP, wire_mask};
    RpcPending *stopping = &peer.requests[RPC_CLIENT_STOP_SLOT];
    unsigned channel;
    uint16_t sequence;
    RpcResult sent;
    if (downstream_bus == NULL) return RPC_NOT_READY;
    if ((mask & RPC_SLAVE_MASK) == 0U) return RPC_OK;
    if (!peer.connected) {
        if (mask == RPC_BUSY_MASK_ALL) peer_stop_needed = true;
        return RPC_NOT_READY;
    }
    if (stopping->pending) mask |= peer_stop_mask;
    peer_stop_mask = mask;
    for (channel = RPC_CH_Y; channel <= RPC_CH_GRIP; ++channel) {
        if ((mask & (1U << channel)) != 0U) cancel_peer_slot(channel, result);
    }
    if (peer.requests[RPC_CH_CONTROL].payload[0] == CMD_RECOVER)
        cancel_peer_slot(RPC_CH_CONTROL, result);
    if (mask == RPC_BUSY_MASK_ALL && reason != 0U) {
        payload[0] = CMD_FAULT_STOP;
        payload[1] = reason;
    } else if (stopping->pending && stopping->payload[0] == CMD_FAULT_STOP) {
        memcpy(payload, stopping->payload, RPC_PAYLOAD_SIZE);
    } else if (mask != effective_mask(wire_mask)) {
        payload[1] = mask;
    }
    if (stopping->pending && memcmp(stopping->payload, payload, RPC_PAYLOAD_SIZE) == 0)
        return RPC_OK;

    stopping->pending = false;
    if (down_mailbox != 0U && (!frame_current(&down_in_flight) ||
        (down_in_flight.extended && frame_sequence(down_in_flight.identifier) == 0U)) &&
        HAL_CAN_IsTxMessagePending(downstream_bus, down_mailbox) != 0U)
        (void)HAL_CAN_AbortTxRequest(downstream_bus, down_mailbox);
    prune_tx();
    sent = peer_request(RPC_CH_CONTROL, payload, &sequence);
    if (sent != RPC_OK) overflow = true;
    return sent;
}

RpcResult CanLink_StopPeer(uint8_t ch_mask, uint8_t reason)
{
    uint32_t mask = lock();
    RpcResult result;
    if ((ch_mask & (uint8_t)~RPC_BUSY_MASK_ALL) != 0U) result = RPC_BAD_COMMAND;
    else result = ready ? stop_peer(ch_mask, reason, RPC_CANCELLED) : RPC_NOT_READY;
    refresh_state();
    flush();
    unlock(mask);
    return result;
}

RpcResult CanLink_RecoverPeer(void)
{
    uint8_t payload[RPC_PAYLOAD_SIZE] = {CMD_RECOVER};
    uint16_t sequence;
    return CanLink_PeerRequest(RPC_CH_CONTROL, payload, &sequence);
}

bool CanLink_PeerConnected(void)
{
    uint32_t mask = lock();
    bool connected = peer.connected;
    unlock(mask);
    return connected;
}

uint8_t CanLink_PeerBusyMask(void)
{
    uint32_t mask = lock();
    uint8_t busy = peer_busy_mask();
    unlock(mask);
    return busy;
}

void CanLink_GetBoardState(BoardState *state)
{
    uint32_t mask = lock();
    *state = board_state;
    unlock(mask);
}

void CanLink_SetLocalMasks(uint8_t busy_mask, uint8_t homed_mask, uint8_t sw_mask)
{
    uint32_t mask = lock();
    uint8_t owned = server.board == RPC_BOARD_MASTER ? RPC_MASK_X : RPC_SLAVE_MASK;
    local_busy = busy_mask & owned;
    local_homed = homed_mask & owned;
    local_switches = sw_mask & owned & RPC_SW_MASK_ALL;
    refresh_state();
    unlock(mask);
}

static void set_channel_bit(uint8_t *mask, uint8_t bit, bool set)
{
    if (set) *mask |= bit;
    else *mask &= (uint8_t)~bit;
}

static void update_motion_status(const uint8_t payload[RPC_PAYLOAD_SIZE],
                                  uint8_t *homed, uint8_t *switches)
{
    RpcChannel channel = Cmd_ChannelOf(payload[1]);
    uint8_t bit;
    if (payload[0] != RPC_COMPLETED || !Cmd_IsMotionChannel(channel)) return;
    bit = (uint8_t)(1U << channel);
    if (channel == RPC_CH_GRIP) {
        if (payload[1] == CMD_GRIP_INIT || payload[1] == CMD_GRIP_GET_STATE)
            set_channel_bit(homed, bit, payload[2] == 5U);
    } else if ((payload[1] & 0x0FU) == 4U) {
        set_channel_bit(homed, bit, (payload[6] & CMD_POS_HOMED) != 0U);
        set_channel_bit(switches, bit, (payload[6] & CMD_POS_SW) != 0U);
    } else if ((payload[1] & 0x0FU) <= 3U) {
        set_channel_bit(homed, bit, payload[6] != 0U);
    }
}

static uint32_t dispatch_token(void)
{
    if (server.dispatching < 0) return 0U;
    return Rpc_Identifier(server.board, server.generation,
                          server.records[(unsigned)server.dispatching].sequence, false);
}

uint32_t CanLink_DispatchToken(void)
{
    uint32_t mask = lock();
    uint32_t token = dispatch_token();
    unlock(mask);
    return token;
}

bool CanLink_CompleteDispatch(const uint8_t payload[RPC_PAYLOAD_SIZE])
{
    uint32_t mask = lock();
    bool completed = false;
    uint8_t response[RPC_PAYLOAD_SIZE];
    if (server.dispatching >= 0) {
        RpcRecord *record = &server.records[(unsigned)server.dispatching];
        if (Cmd_IsMotionChannel(record->channel) && record->response[0] == RPC_ACCEPTED) {
            Rpc_CompleteDispatch(&server, payload, response);
            update_motion_status(response, &local_homed, &local_switches);
            refresh_state();
            completed = true;
        }
    }
    unlock(mask);
    return completed;
}

bool CanLink_PublishChannel(RpcChannel channel, uint32_t token,
                            const uint8_t payload[RPC_PAYLOAD_SIZE], RpcPhase phase)
{
    uint32_t mask = lock();
    uint8_t response[RPC_PAYLOAD_SIZE];
    uint16_t sequence;
    bool published = false;
    if (ready && Cmd_IsMotionChannel(channel) && Rpc_HasActiveChannel(&server, channel) &&
        peer_route[channel] == 0U && (phase == RPC_COMPLETED || phase == RPC_FAILED ||
                                     phase == RPC_PROGRESS)) {
        const RpcRecord *record = &server.records[(unsigned)server.active[channel]];
        if (Rpc_Identifier(server.board, server.generation, record->sequence, false) == token) {
            published = Rpc_PublishChannel(&server, channel, payload, phase, &sequence, response);
            if (published) update_motion_status(response, &local_homed, &local_switches);
            refresh_state();
            if (published) reply(sequence, response);
            flush();
        }
    }
    unlock(mask);
    return published;
}

static void apply_stop(uint8_t wire_mask, uint8_t reason, bool fault, RpcResult result)
{
    uint8_t mask;
    unsigned channel;
    /* Recovery can have enabled drives on either board. Cancel it as a unit,
     * even if the incoming STOP requests just one axis. */
    if (Rpc_HasActiveChannel(&server, RPC_CH_CONTROL) ||
        (peer.requests[RPC_CH_CONTROL].pending &&
         peer.requests[RPC_CH_CONTROL].payload[0] == CMD_RECOVER)) wire_mask = 0U;
    mask = effective_mask(wire_mask);
    if (fault) BoardState_LatchFault(&board_state, reason);
    else if (mask == RPC_BUSY_MASK_ALL) BoardState_BeginStop(&board_state);
    refresh_state();
    CanLink_OnStop(mask, reason);

    for (channel = 0U; channel < RPC_MOTION_CHANNELS; ++channel) {
        if ((mask & (1U << channel)) != 0U)
            cancel_upstream((RpcChannel)channel, result);
    }
    recovery_token = 0U;
    cancel_upstream(RPC_CH_CONTROL, result);
    if (downstream_bus != NULL) (void)stop_peer(wire_mask, 0U, result);
    if (mask == RPC_BUSY_MASK_ALL) BoardState_EndStop(&board_state);
    refresh_state();
}

static void lose_peer(uint32_t now)
{
    unsigned slot;
    uint32_t nonce;
    apply_stop(0U, RPC_TIMEOUT, true, RPC_TIMEOUT);
    /* Attempt a STOP on the last known session before opening a new one. */
    flush();
    peer.connected = false;
    peer_busy = peer_homed = peer_switches = peer_stop_mask = 0U;
    peer_stop_needed = true;
    refresh_state();
    for (slot = 0U; slot < RPC_CLIENT_SLOTS; ++slot) cancel_peer_slot(slot, RPC_TIMEOUT);
    nonce = advance_session(false, true) >> 8;
    RpcClient_Init(&peer, RPC_BOARD_SLAVE, nonce, now);
    peer.nonce = nonce;
    prune_tx();
    CanLink_OnPeerStatus(BOARD_FAULT, RPC_TIMEOUT, 0U, 0U, 0U);
}

static void recover_state(uint8_t response[RPC_PAYLOAD_SIZE])
{
    BoardState_Recover(&board_state, 0U);
    refresh_state();
    memset(response, 0, RPC_PAYLOAD_SIZE);
    response[0] = RPC_COMPLETED;
    response[1] = CMD_RECOVER;
    response[2] = server.state;
    response[3] = server.fault;
}

uint32_t CanLink_DeferRecovery(void)
{
    uint32_t mask = lock();
    if (in_recover_callback && recovery_token == 0U) {
        if (downstream_bus == NULL) (void)Rpc_DeferControl(&server);
        if (server.deferred_control >= 0) {
            const RpcRecord *record = &server.records[(unsigned)server.deferred_control];
            if (record->payload[0] == CMD_RECOVER) {
                recovery_token = Rpc_Identifier(server.board, server.generation,
                                               record->sequence, false);
            }
        }
    }
    {
        uint32_t token = in_recover_callback ? recovery_token : 0U;
        unlock(mask);
        return token;
    }
}

bool CanLink_PublishRecovery(uint32_t token, RpcResult result)
{
    uint32_t mask = lock();
    uint8_t response[RPC_PAYLOAD_SIZE] = {0};
    uint16_t sequence;
    bool published = false;
    if (ready && token != 0U && token == recovery_token &&
        Rpc_HasActiveChannel(&server, RPC_CH_CONTROL)) {
        RpcPhase phase = result == RPC_OK ? RPC_COMPLETED : RPC_FAILED;
        recovery_token = 0U;
        if (result == RPC_OK) {
            recover_state(response);
        } else {
            BoardState_LatchFault(&board_state, (uint8_t)result);
            refresh_state();
            response[2] = (uint8_t)result;
            response[3] = server.state;
            response[4] = server.fault;
        }
        published = Rpc_PublishChannel(&server, RPC_CH_CONTROL, response, phase,
                                       &sequence, response);
        if (published) reply(sequence, response);
        if (result != RPC_OK) apply_stop(0U, (uint8_t)result, true, result);
        flush();
    }
    unlock(mask);
    return published;
}

static RpcResult recover_local(uint8_t response[RPC_PAYLOAD_SIZE])
{
    RpcResult result;
    in_recover_callback = true;
    result = CanLink_OnRecover();
    in_recover_callback = false;
    if (result == RPC_OK && recovery_token == 0U) recover_state(response);
    return result;
}

static void dispatch_status(uint8_t response[RPC_PAYLOAD_SIZE])
{
    uint8_t data[RPC_PAYLOAD_SIZE] = {0, CMD_STATUS, server.state, server.fault,
                                    board_state.busy_mask, board_state.homed_mask,
                                    board_state.sw_mask, board_state.slave_online};
    Rpc_CompleteDispatch(&server, data, response);
}

static RpcResult dispatch_led(const uint8_t payload[RPC_PAYLOAD_SIZE],
                              uint8_t response[RPC_PAYLOAD_SIZE])
{
    uint8_t request[RPC_PAYLOAD_SIZE];
    uint8_t data[RPC_PAYLOAD_SIZE] = {0, CMD_LED_SET};
    unsigned component;
    RpcResult result;
    if (payload[6] != 0U || payload[7] != 0U) return RPC_BAD_COMMAND;
    if (server.board != RPC_BOARD_MASTER) return RPC_BAD_COMMAND;
    if (payload[1] > 1U || payload[5] >= CMD_LED_COUNT) return RPC_RANGE;
    memcpy(request, payload, RPC_PAYLOAD_SIZE);
    for (component = 2U; component <= 4U; ++component) {
        if (request[component] > CMD_LED_MAX_COMPONENT) request[component] = CMD_LED_MAX_COMPONENT;
    }
    result = CanLink_OnCommand(RPC_CH_CONTROL, request);
    if (result == RPC_OK) {
        memcpy(&data[2], &request[1], 5U);
        Rpc_CompleteDispatch(&server, data, response);
    }
    return result;
}

static bool zero_bytes(const uint8_t *data, unsigned count)
{
    unsigned index;
    for (index = 0U; index < count; ++index) {
        if (data[index] != 0U) return false;
    }
    return true;
}

static RpcResult dispatch(RpcChannel channel, uint16_t sequence,
                          const uint8_t payload[RPC_PAYLOAD_SIZE],
                          uint8_t response[RPC_PAYLOAD_SIZE])
{
    uint8_t data[RPC_PAYLOAD_SIZE] = {0};
    RpcResult result = BoardState_CheckCommand(&board_state, payload[0]);
    if (result != RPC_OK) return result;
    if (Cmd_IsMotionChannel(channel) && Rpc_HasActiveChannel(&server, RPC_CH_CONTROL))
        return RPC_BUSY;
    if (server.board == RPC_BOARD_SLAVE && channel == RPC_CH_X) return RPC_BAD_COMMAND;
    if (server.board == RPC_BOARD_MASTER && Cmd_IsSlaveCommand(payload[0]))
        return peer_request(channel, payload, &peer_route[channel]);
    if (payload[0] == CMD_X_MOVE_ABS || payload[0] == CMD_Y_MOVE_ABS ||
        payload[0] == CMD_Z_MOVE_ABS) {
        if ((board_state.homed_mask & (1U << channel)) == 0U) return RPC_NOT_READY;
        if (Cmd_ReadBeI32(&payload[1]) < 0) return RPC_RANGE;
    }
    if (channel == RPC_CH_CONTROL && payload[0] != CMD_LED_SET) {
        unsigned reserved = Cmd_IsStop(payload[0]) ? 2U : 1U;
        if (!zero_bytes(&payload[reserved], RPC_PAYLOAD_SIZE - reserved)) return RPC_BAD_COMMAND;
    }

    switch (payload[0]) {
    case CMD_STATUS:
        dispatch_status(response);
        break;
    case CMD_VERSION:
        data[2] = FW_VERSION_MAJOR;
        data[3] = FW_VERSION_MINOR;
        data[4] = FW_VERSION_PATCH;
        data[5] = server.board;
        data[6] = RPC_VERSION;
        Rpc_CompleteDispatch(&server, data, response);
        break;
    case CMD_STOP:
    case CMD_FAULT_STOP:
        if (payload[0] == CMD_FAULT_STOP) {
            apply_stop(0U, payload[1], true, RPC_CANCELLED);
        } else {
            if ((payload[1] & (uint8_t)~RPC_BUSY_MASK_ALL) != 0U) return RPC_BAD_COMMAND;
            apply_stop(payload[1], 0U, false, RPC_CANCELLED);
        }
        data[2] = payload[1];
        data[3] = server.state;
        Rpc_CompleteDispatch(&server, data, response);
        break;
    case CMD_RECOVER:
        if (board_state.busy_mask != 0U || Rpc_HasActiveChannel(&server, RPC_CH_CONTROL))
            return RPC_BUSY;
        if (downstream_bus != NULL) {
            result = peer_request(RPC_CH_CONTROL, payload, &peer_route[RPC_CH_CONTROL]);
            if (result == RPC_OK) (void)Rpc_DeferControl(&server);
        } else {
            result = recover_local(data);
            if (result == RPC_OK && recovery_token == 0U) Rpc_CompleteDispatch(&server, data, response);
        }
        if (result == RPC_OK) recovery_started = HAL_GetTick();
        break;
    case CMD_RELEASE:
        if (board_state.busy_mask != 0U || board_state.state == BOARD_STOPPING ||
            Rpc_HasActiveChannel(&server, RPC_CH_CONTROL) ||
            peer.requests[RPC_CLIENT_STOP_SLOT].pending) return RPC_BUSY;
        Rpc_CompleteDispatch(&server, data, response);
        released_sequence = sequence;
        break;
    case CMD_LED_SET:
        result = dispatch_led(payload, response);
        break;
    default:
        result = CanLink_OnCommand(channel, payload);
        break;
    }
    return result;
}

static void receive_request(uint8_t generation, uint16_t sequence,
                             const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now)
{
    uint8_t response[RPC_PAYLOAD_SIZE];
    RpcChannel channel = Cmd_ChannelOf(payload[0]);
    if (released_sequence != 0U && (generation != server.generation ||
        sequence != released_sequence || payload[0] != CMD_RELEASE)) return;
    if (sequence == 0U) {
        if (payload[0] == CMD_HEARTBEAT && zero_bytes(&payload[1], 7U) &&
            Rpc_Contact(&server, generation, now)) {
            uint8_t heartbeat[RPC_PAYLOAD_SIZE] = {RPC_HEARTBEAT, server.state, server.fault,
                                                   board_state.busy_mask, board_state.homed_mask,
                                                   board_state.sw_mask, board_state.slave_online};
            reply(0U, heartbeat);
        }
        return;
    }

    if (Rpc_Receive(&server, generation, sequence, payload, channel, now, response)) {
        RpcRecord *record = &server.records[(unsigned)server.dispatching];
        RpcResult result = dispatch(channel, sequence, payload, response);
        if (result != RPC_OK) Rpc_RejectDispatch(&server, result, response);
        refresh_state();
        if (record->response[0] == RPC_ACCEPTED) {
            record->response[3] = server.state;
            record->response[4] = server.fault;
        }
        memcpy(response, record->response, RPC_PAYLOAD_SIZE);
        Rpc_EndDispatch(&server);
    }
    reply(sequence, response);
}

static void receive_hello(const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now)
{
    uint32_t nonce = Cmd_ReadBe32(payload);
    uint8_t generation = server.generation;
    if (nonce == 0U || payload[4] != RPC_VERSION || !zero_bytes(&payload[5], 3U)) return;
    if (nonce == server.client_nonce && (released_sequence != 0U || server.timeout_reported))
        return;
    if (server.connected && nonce != server.client_nonce) {
        uint32_t count;
        if (released_sequence == 0U && !server.timeout_reported)
            apply_stop(0U, RPC_TIMEOUT, true, RPC_CANCELLED);
        count = advance_session(true, false);
        if (count == 0U) {
            apply_stop(0U, RPC_FAULT_LOCKED, true, RPC_FAULT_LOCKED);
            server.generation = 0U;
            server.connected = false;
            hello_reply(nonce);
            return;
        }
        generation = (uint8_t)count;
    }
    if (generation == 0U) return;
    (void)Rpc_Connect(&server, nonce, generation, now);
    released_sequence = 0U;
    prune_tx();
    hello_reply(nonce);
}

static void receive_peer_status(uint8_t state, uint8_t fault, uint8_t busy,
                                uint8_t homed, uint8_t switches)
{
    peer_busy = busy & RPC_SLAVE_MASK;
    peer_homed = homed & RPC_SLAVE_MASK;
    peer_switches = switches & RPC_SLAVE_MASK & RPC_SW_MASK_ALL;
    refresh_state();
    if (state == BOARD_FAULT && board_state.state != BOARD_FAULT)
        apply_stop(0U, fault != 0U ? fault : RPC_DRIVE_ERROR, true, RPC_CANCELLED);
    CanLink_OnPeerStatus(state, fault, peer_busy, peer_homed, peer_switches);
}

static void receive_peer_hello(const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now)
{
    uint32_t nonce = Cmd_ReadBe32(payload);
    bool was_connected = peer.connected;
    if (payload[7] != RPC_VERSION || payload[5] > BOARD_FAULT) return;
    if (was_connected && (nonce == 0U || (nonce == peer.nonce && payload[4] != peer.generation))) {
        lose_peer(now);
        return;
    }
    if (peer.nonce != 0U && RpcClient_AcceptHello(&peer, payload, now) && !was_connected) {
        if (peer_stop_needed && stop_peer(0U, 0U, RPC_CANCELLED) == RPC_OK)
            peer_stop_needed = false;
        receive_peer_status(payload[5], payload[6], 0U, 0U, 0U);
    }
}

static void receive_peer(uint32_t identifier, const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now)
{
    RpcClientEvent event;
    RpcChannel channel;
    uint8_t response[RPC_PAYLOAD_SIZE];
    uint16_t sequence;
    if (payload[0] == RPC_COMPLETED && Cmd_IsStop(payload[1]) &&
        (payload[2] != peer.requests[RPC_CLIENT_STOP_SLOT].payload[1] ||
         (peer_stop_mask == RPC_BUSY_MASK_ALL &&
          (payload[3] < BOARD_STOPPING || payload[3] > BOARD_FAULT)))) return;
    if (!RpcClient_Receive(&peer, identifier, payload, now, &event)) return;
    if (event.phase == RPC_HEARTBEAT) {
        receive_peer_status(payload[1], payload[2], payload[3], payload[4], payload[5]);
        return;
    }
    if (event.phase == RPC_ACCEPTED) return;
    channel = event.channel;
    if (event.phase == RPC_PROGRESS) {
        if (peer_route[channel] == event.sequence &&
            Rpc_PublishChannel(&server, channel, payload, event.phase, &sequence, response))
            reply(sequence, response);
        return;
    }
    if (Cmd_IsStop(payload[1])) {
        if (event.result == RPC_OK) {
            peer_busy &= (uint8_t)~peer_stop_mask;
            peer_stop_mask = 0U;
        } else {
            lose_peer(now);
        }
    } else if (Cmd_IsMotionChannel(channel)) {
        if (event.phase != RPC_REJECTED) peer_busy &= (uint8_t)~(1U << channel);
        update_motion_status(event.payload, &peer_homed, &peer_switches);
    } else if (payload[1] == CMD_STATUS && event.result == RPC_OK) {
        receive_peer_status(payload[2], payload[3], payload[4], payload[5], payload[6]);
    }
    if (!Cmd_IsStop(payload[1]) && peer_route[channel] == event.sequence) {
        bool recovery_failed = payload[1] == CMD_RECOVER && event.phase == RPC_FAILED;
        peer_route[channel] = 0U;
        if (payload[1] == CMD_RECOVER && event.result == RPC_OK) {
            /* A1 arrives only once the slave's recovery workers are idle. */
            peer_busy = 0U;
            event.result = recover_local(event.payload);
            if (event.result != RPC_OK) {
                recovery_failed = true;
                event.phase = RPC_FAILED;
                memset(event.payload, 0, RPC_PAYLOAD_SIZE);
                event.payload[0] = RPC_FAILED;
                event.payload[1] = CMD_RECOVER;
                event.payload[2] = (uint8_t)event.result;
                event.payload[3] = server.state;
                event.payload[4] = server.fault;
            }
        }
        if (recovery_failed) {
            BoardState_LatchFault(&board_state, (uint8_t)event.result);
            refresh_state();
            event.payload[3] = server.state;
            event.payload[4] = server.fault;
        }
        if (!(channel == RPC_CH_CONTROL && recovery_token != 0U) &&
            Rpc_PublishChannel(&server, channel, event.payload, event.phase, &sequence, response))
            reply(sequence, response);
        if (recovery_failed) apply_stop(0U, (uint8_t)event.result, true, event.result);
    }
    refresh_state();
    CanLink_OnPeerCompleted(channel, event.payload, event.result);
}

static void check_watchdogs(uint32_t now)
{
    bool upstream_timeout = released_sequence == 0U && Rpc_CheckTimeout(&server, now);
    bool recovery_timeout = Rpc_HasActiveChannel(&server, RPC_CH_CONTROL) &&
                            now - recovery_started >= RPC_RECOVERY_TIMEOUT_MS;
    if (RpcClient_TimedOut(&peer, now)) lose_peer(now);
    else if (overflow || upstream_timeout || recovery_timeout)
        apply_stop(0U, RPC_TIMEOUT, true, RPC_TIMEOUT);
    overflow = false;
}

bool CanLink_OnFrame(CAN_HandleTypeDef *can, const CAN_RxHeaderTypeDef *header,
                     const uint8_t payload[RPC_PAYLOAD_SIZE])
{
    uint32_t mask = lock();
    uint32_t now = HAL_GetTick();
    bool handled = false;
    uint8_t board, generation;
    uint16_t sequence;

    if (ready && can != NULL && header->DLC == RPC_PAYLOAD_SIZE && header->RTR == CAN_RTR_DATA) {
        check_watchdogs(now);
        if (can == upstream_bus && header->IDE == CAN_ID_STD &&
            header->StdId == (RPC_HELLO_REQUEST | (uint32_t)server.board)) {
            receive_hello(payload, now);
            handled = true;
        } else if (can == downstream_bus && header->IDE == CAN_ID_STD &&
                   header->StdId == (RPC_HELLO_REPLY | RPC_BOARD_SLAVE)) {
            receive_peer_hello(payload, now);
            handled = true;
        } else if (can == upstream_bus && header->IDE == CAN_ID_EXT &&
                   Rpc_DecodeIdentifier(header->ExtId, false, &board, &generation, &sequence) &&
                   board == server.board) {
            receive_request(generation, sequence, payload, now);
            handled = true;
        } else if (can == downstream_bus && header->IDE == CAN_ID_EXT &&
                   Rpc_DecodeIdentifier(header->ExtId, true, &board, &generation, &sequence) &&
                   board == RPC_BOARD_SLAVE) {
            receive_peer(header->ExtId, payload, now);
            handled = true;
        }
        flush();
    }
    unlock(mask);
    return handled;
}

static void service_retries(uint32_t now)
{
    unsigned slot;
    for (slot = 0U; slot < RPC_CLIENT_SLOTS; ++slot) {
        uint8_t payload[RPC_PAYLOAD_SIZE];
        uint32_t identifier;
        RpcPending *request = &peer.requests[slot];
        if (!request->pending) continue;
        identifier = Rpc_Identifier(peer.board, peer.generation, request->sequence, false);
        if (queued_frame(downstream_bus, identifier, true) != NULL) continue;
        if (tx_count >= (slot == RPC_CLIENT_STOP_SLOT ? TX_CAPACITY : TX_PERIODIC_LIMIT))
            continue;
        switch (RpcClient_Retry(&peer, slot, now, &identifier, payload)) {
        case RPC_RETRY_SEND:
            (void)enqueue(downstream_bus, identifier, true, payload);
            break;
        case RPC_RETRY_EXPIRED:
            lose_peer(now);
            return;
        default:
            break;
        }
    }
}

void CanLink_Tick(void)
{
    uint32_t mask = lock();
    uint32_t now = HAL_GetTick();
    if (ready) {
        check_watchdogs(now);
        if (now - last_periodic >= RPC_HEARTBEAT_MS) {
            uint8_t periodic[RPC_PAYLOAD_SIZE] = {CMD_HEARTBEAT};
            last_periodic = now;
            if (!server.connected || server.timeout_reported || released_sequence != 0U)
                hello_reply(0U);
            if (peer.connected && !peer.requests[RPC_CLIENT_STOP_SLOT].pending) {
                enqueue_periodic(downstream_bus, Rpc_Identifier(peer.board, peer.generation, 0U,
                                                               false), true, periodic);
            } else if (downstream_bus != NULL && !peer.connected && peer.nonce != 0U) {
                RpcClient_Hello(&peer, periodic);
                enqueue_periodic(downstream_bus, RPC_HELLO_REQUEST | peer.board, false, periodic);
            }
        }
        if (peer.connected) service_retries(now);
        flush();
    }
    unlock(mask);
}
