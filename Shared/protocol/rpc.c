#include "rpc.h"
#include <string.h>

uint32_t Rpc_Identifier(uint8_t board, uint8_t generation, uint16_t sequence, bool reply)
{
    return RPC_MARKER | (reply ? RPC_REPLY_BIT : 0U) |
           ((uint32_t)(sequence & RPC_SEQUENCE_MASK) << 12) |
           ((uint32_t)generation << 4) | (board & 0x0FU);
}

bool Rpc_DecodeIdentifier(uint32_t identifier, bool reply, uint8_t *board,
                          uint8_t *generation, uint16_t *sequence)
{
    if ((identifier & 0xF0000000UL) != RPC_MARKER ||
        ((identifier & RPC_REPLY_BIT) != 0U) != reply) return false;
    *board = (uint8_t)(identifier & 0x0FU);
    *generation = (uint8_t)((identifier >> 4) & 0xFFU);
    *sequence = (uint16_t)((identifier >> 12) & RPC_SEQUENCE_MASK);
    return true;
}

void Rpc_Init(RpcServer *server, uint8_t board, uint8_t generation, uint32_t now)
{
    unsigned channel;
    memset(server, 0, sizeof(*server));
    server->board = board;
    server->generation = generation;
    server->last_contact_ms = now;
    server->dispatching = -1;
    server->deferred_control = -1;
    for (channel = 0; channel < RPC_MOTION_CHANNELS; ++channel)
        server->active[channel] = -1;
}

bool Rpc_Connect(RpcServer *server, uint32_t nonce, uint8_t generation, uint32_t now)
{
    bool replaced = server->connected;
    uint8_t state = server->state;
    uint8_t fault = server->fault;
    if (nonce == 0U || generation == 0U) return false;
    if (replaced && generation == server->generation) return false;

    Rpc_Init(server, server->board, generation, now);
    server->state = state;
    server->fault = fault;
    server->client_nonce = nonce;
    server->connected = true;
    return replaced;
}

static void result_frame(const RpcServer *server, uint8_t response[RPC_PAYLOAD_SIZE],
                          uint8_t command, RpcPhase phase, RpcResult result)
{
    memset(response, 0, RPC_PAYLOAD_SIZE);
    response[0] = (uint8_t)phase;
    response[1] = command;
    response[2] = (uint8_t)result;
    response[3] = server->state;
    response[4] = server->fault;
}

static int find_record(const RpcServer *server, uint16_t sequence)
{
    unsigned index;
    for (index = 0; index < RPC_CACHE_SIZE; ++index) {
        if (server->records[index].valid && server->records[index].sequence == sequence)
            return (int)index;
    }
    return -1;
}

static bool pinned(const RpcServer *server, int index)
{
    unsigned channel;
    if (index == server->deferred_control) return true;
    for (channel = 0; channel < RPC_MOTION_CHANNELS; ++channel) {
        if (index == server->active[channel]) return true;
    }
    return false;
}

static int allocate_record(RpcServer *server)
{
    unsigned index = server->next_cache;
    while (pinned(server, (int)index))
        index = (index + 1U) % RPC_CACHE_SIZE;
    server->next_cache = (uint8_t)((index + 1U) % RPC_CACHE_SIZE);
    return (int)index;
}

static int8_t *active_slot(RpcServer *server, RpcChannel channel)
{
    if (Cmd_IsMotionChannel(channel)) return &server->active[channel];
    if (channel == RPC_CH_CONTROL) return &server->deferred_control;
    return NULL;
}

bool Rpc_Receive(RpcServer *server, uint8_t generation, uint16_t sequence,
                 const uint8_t payload[RPC_PAYLOAD_SIZE], RpcChannel channel, uint32_t now,
                 uint8_t response[RPC_PAYLOAD_SIZE])
{
    int index;
    uint16_t distance;
    RpcRecord *record;
    RpcResult result = RPC_OK;
    server->dispatching = -1;
    if (!server->connected || server->timeout_reported || generation != server->generation ||
        sequence == 0U || sequence > RPC_SEQUENCE_MASK) {
        result_frame(server, response, payload[0], RPC_REJECTED, RPC_STALE);
        return false;
    }

    index = find_record(server, sequence);
    if (index >= 0) {
        record = &server->records[index];
        if (memcmp(record->payload, payload, RPC_PAYLOAD_SIZE) == 0)
            memcpy(response, record->response, RPC_PAYLOAD_SIZE);
        else
            result_frame(server, response, payload[0], RPC_REJECTED, RPC_BAD_COMMAND);
        return false;
    }

    distance = (uint16_t)(((uint32_t)sequence - server->newest_sequence) & RPC_SEQUENCE_MASK);
    if (server->newest_sequence != 0U && (distance == 0U || distance >= 0x4000U)) {
        result_frame(server, response, payload[0], RPC_REJECTED, RPC_STALE);
        return false;
    }
    server->newest_sequence = sequence;

    if (channel == RPC_CH_INVALID || channel != Cmd_ChannelOf(payload[0]) ||
        payload[0] == CMD_HEARTBEAT) {
        result = RPC_BAD_COMMAND;
    } else {
        server->last_contact_ms = now;
        if (Cmd_IsMotionChannel(channel) && Rpc_HasActiveChannel(server, channel))
            result = RPC_BUSY;
    }

    index = allocate_record(server);
    record = &server->records[index];
    record->sequence = sequence;
    record->channel = channel;
    record->valid = true;
    memcpy(record->payload, payload, RPC_PAYLOAD_SIZE);
    result_frame(server, response, payload[0], result == RPC_OK ? RPC_ACCEPTED : RPC_REJECTED,
                 result);
    memcpy(record->response, response, RPC_PAYLOAD_SIZE);
    if (result != RPC_OK) return false;

    if (Cmd_IsMotionChannel(channel)) server->active[channel] = (int8_t)index;
    server->dispatching = (int8_t)index;
    return true;
}

static void finish_dispatch(RpcServer *server, const uint8_t response[RPC_PAYLOAD_SIZE])
{
    RpcRecord *record = &server->records[(unsigned)server->dispatching];
    int8_t *slot = active_slot(server, record->channel);
    memcpy(record->response, response, RPC_PAYLOAD_SIZE);
    if (slot != NULL && *slot == server->dispatching) *slot = -1;
}

void Rpc_RejectDispatch(RpcServer *server, RpcResult reason, uint8_t response[RPC_PAYLOAD_SIZE])
{
    if (server->dispatching < 0) return;
    result_frame(server, response, server->records[(unsigned)server->dispatching].payload[0],
                 RPC_REJECTED, reason);
    finish_dispatch(server, response);
}

void Rpc_CompleteDispatch(RpcServer *server, const uint8_t payload[RPC_PAYLOAD_SIZE],
                          uint8_t response[RPC_PAYLOAD_SIZE])
{
    if (server->dispatching < 0) return;
    memmove(response, payload, RPC_PAYLOAD_SIZE);
    response[0] = RPC_COMPLETED;
    response[1] = server->records[(unsigned)server->dispatching].payload[0];
    finish_dispatch(server, response);
}

void Rpc_EndDispatch(RpcServer *server)
{
    server->dispatching = -1;
}

bool Rpc_DeferControl(RpcServer *server)
{
    if (server->dispatching < 0 || server->deferred_control >= 0 ||
        server->records[(unsigned)server->dispatching].channel != RPC_CH_CONTROL)
        return false;
    server->deferred_control = server->dispatching;
    return true;
}

bool Rpc_PublishChannel(RpcServer *server, RpcChannel channel,
                        const uint8_t payload[RPC_PAYLOAD_SIZE], RpcPhase phase,
                        uint16_t *sequence, uint8_t response[RPC_PAYLOAD_SIZE])
{
    int8_t *slot = active_slot(server, channel);
    RpcRecord *record;
    if (slot == NULL || *slot < 0 ||
        (phase != RPC_PROGRESS && phase != RPC_COMPLETED &&
         phase != RPC_FAILED && phase != RPC_REJECTED)) return false;
    record = &server->records[(unsigned)*slot];
    *sequence = record->sequence;
    memmove(response, payload, RPC_PAYLOAD_SIZE);
    response[0] = (uint8_t)phase;
    response[1] = record->payload[0];
    if (phase != RPC_PROGRESS) {
        memcpy(record->response, response, RPC_PAYLOAD_SIZE);
        *slot = -1;
    }
    return true;
}

bool Rpc_CancelChannel(RpcServer *server, RpcChannel channel, RpcResult reason,
                       uint16_t *sequence, uint8_t response[RPC_PAYLOAD_SIZE])
{
    uint8_t payload[RPC_PAYLOAD_SIZE];
    int8_t *slot = active_slot(server, channel);
    if (slot == NULL || *slot < 0) return false;
    result_frame(server, payload, server->records[(unsigned)*slot].payload[0], RPC_FAILED, reason);
    return Rpc_PublishChannel(server, channel, payload, RPC_FAILED, sequence, response);
}

bool Rpc_HasActiveChannel(const RpcServer *server, RpcChannel channel)
{
    if (Cmd_IsMotionChannel(channel)) return server->active[channel] >= 0;
    return channel == RPC_CH_CONTROL && server->deferred_control >= 0;
}

uint8_t Rpc_BusyMask(const RpcServer *server)
{
    uint8_t mask = 0U;
    unsigned channel;
    for (channel = 0; channel < RPC_MOTION_CHANNELS; ++channel) {
        if (server->active[channel] >= 0) mask |= (uint8_t)(1U << channel);
    }
    return mask;
}

bool Rpc_Contact(RpcServer *server, uint8_t generation, uint32_t now)
{
    if (!server->connected || server->timeout_reported || generation != server->generation)
        return false;
    server->last_contact_ms = now;
    return true;
}

bool Rpc_CheckTimeout(RpcServer *server, uint32_t now)
{
    if (!server->connected || server->timeout_reported ||
        now - server->last_contact_ms < RPC_TIMEOUT_MS) return false;
    server->timeout_reported = true;
    return true;
}
