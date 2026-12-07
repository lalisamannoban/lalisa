#include "client.h"
#include <string.h>

void RpcClient_Init(RpcClient *client, uint8_t board, uint32_t nonce, uint32_t now)
{
    memset(client, 0, sizeof(*client));
    client->board = board;
    client->nonce = nonce != 0U ? nonce : 1U;
    client->last_seen = now;
}

void RpcClient_Hello(const RpcClient *client, uint8_t payload[RPC_PAYLOAD_SIZE])
{
    memset(payload, 0, RPC_PAYLOAD_SIZE);
    Cmd_WriteBe32(payload, client->nonce);
    payload[4] = RPC_VERSION;
}

bool RpcClient_AcceptHello(RpcClient *client, const uint8_t payload[RPC_PAYLOAD_SIZE],
                           uint32_t now)
{
    if (payload[7] != RPC_VERSION || Cmd_ReadBe32(payload) != client->nonce ||
        payload[4] == 0U || (client->connected && client->generation != payload[4]))
        return false;
    if (!client->connected) {
        client->generation = payload[4];
        client->connected = true;
        client->last_seen = now;
    }
    return true;
}

static bool sequence_in_use(const RpcClient *client, uint16_t sequence)
{
    unsigned slot;
    for (slot = 0; slot < RPC_CLIENT_SLOTS; ++slot) {
        if (client->requests[slot].pending && client->requests[slot].sequence == sequence)
            return true;
    }
    return false;
}

RpcResult RpcClient_Request(RpcClient *client, RpcChannel channel,
                            const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now,
                            uint32_t *identifier)
{
    unsigned slot = Cmd_IsStop(payload[0]) ? RPC_CLIENT_STOP_SLOT : (unsigned)channel;
    RpcPending *request;
    if (channel != Cmd_ChannelOf(payload[0]) || channel == RPC_CH_INVALID ||
        payload[0] == CMD_HEARTBEAT) return RPC_BAD_COMMAND;
    if (!client->connected) return RPC_NOT_READY;
    request = &client->requests[slot];
    if (request->pending) return RPC_BUSY;

    do {
        client->next_sequence = (uint16_t)((client->next_sequence + 1U) & RPC_SEQUENCE_MASK);
        if (client->next_sequence == 0U) client->next_sequence = 1U;
    } while (sequence_in_use(client, client->next_sequence));
    request->sequence = client->next_sequence;
    request->sent_at = now;
    request->retries = 0U;
    request->accepted = false;
    request->pending = true;
    memcpy(request->payload, payload, RPC_PAYLOAD_SIZE);
    *identifier = Rpc_Identifier(client->board, client->generation, request->sequence, false);
    return RPC_OK;
}

bool RpcClient_Receive(RpcClient *client, uint32_t identifier,
                       const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now,
                       RpcClientEvent *event)
{
    uint8_t board, generation;
    uint16_t sequence;
    RpcPending *request;
    unsigned slot;
    RpcChannel channel;
    RpcPhase phase = (RpcPhase)payload[0];

    if (!client->connected || !Rpc_DecodeIdentifier(identifier, true, &board, &generation,
                                                     &sequence) ||
        board != client->board || generation != client->generation) return false;
    event->sequence = sequence;
    event->phase = phase;
    event->result = RPC_OK;
    if (sequence == 0U) {
        if (phase != RPC_HEARTBEAT) return false;
        channel = RPC_CH_CONTROL;
    } else {
        if (phase < RPC_ACCEPTED || phase > RPC_PROGRESS) return false;
        channel = Cmd_ChannelOf(payload[1]);
        if (channel == RPC_CH_INVALID) return false;
        slot = Cmd_IsStop(payload[1]) ? RPC_CLIENT_STOP_SLOT : (unsigned)channel;
        request = &client->requests[slot];
        if (!request->pending || request->sequence != sequence ||
            request->payload[0] != payload[1]) return false;

        if (phase == RPC_ACCEPTED || phase == RPC_PROGRESS) {
            if (!request->accepted) request->sent_at = now;
            request->accepted = true;
        } else {
            if (phase != RPC_COMPLETED) {
                if (payload[2] < RPC_BUSY || payload[2] > RPC_LIMIT_HIT) return false;
                event->result = (RpcResult)payload[2];
            }
            request->pending = false;
        }
    }
    client->last_seen = now;
    event->channel = channel;
    memcpy(event->payload, payload, RPC_PAYLOAD_SIZE);
    return true;
}

RpcRetry RpcClient_Retry(RpcClient *client, unsigned slot, uint32_t now,
                         uint32_t *identifier, uint8_t payload[RPC_PAYLOAD_SIZE])
{
    RpcPending *request;
    uint32_t interval;
    if (!client->connected || slot >= RPC_CLIENT_SLOTS) return RPC_RETRY_IDLE;
    request = &client->requests[slot];
    interval = request->accepted ? RPC_RETRY_ACCEPTED_MS : RPC_RETRY_FAST_MS;
    if (!request->pending || now - request->sent_at < interval) return RPC_RETRY_IDLE;
    if (!request->accepted && request->retries >= RPC_MAX_FAST_RETRIES)
        return RPC_RETRY_EXPIRED;
    if (!request->accepted) ++request->retries;
    request->sent_at = now;
    *identifier = Rpc_Identifier(client->board, client->generation, request->sequence, false);
    memcpy(payload, request->payload, RPC_PAYLOAD_SIZE);
    return RPC_RETRY_SEND;
}

bool RpcClient_TimedOut(const RpcClient *client, uint32_t now)
{
    return client->connected && now - client->last_seen >= RPC_TIMEOUT_MS;
}

void RpcClient_CancelChannel(RpcClient *client, RpcChannel channel)
{
    if (Cmd_IsMotionChannel(channel) || channel == RPC_CH_CONTROL)
        client->requests[channel].pending = false;
}

void RpcClient_CancelMotion(RpcClient *client, uint8_t mask)
{
    unsigned channel;
    if (mask == 0U) mask = RPC_BUSY_MASK_ALL;
    for (channel = 0; channel < RPC_MOTION_CHANNELS; ++channel) {
        if ((mask & (1U << channel)) != 0U) RpcClient_CancelChannel(client, (RpcChannel)channel);
    }
}

void RpcClient_CancelAll(RpcClient *client)
{
    memset(client->requests, 0, sizeof(client->requests));
}

uint8_t RpcClient_BusyMask(const RpcClient *client)
{
    unsigned channel;
    uint8_t mask = 0U;
    for (channel = 0; channel < RPC_MOTION_CHANNELS; ++channel) {
        if (client->requests[channel].pending) mask |= (uint8_t)(1U << channel);
    }
    return mask;
}
