#ifndef FUSANG_RPC_CLIENT_H
#define FUSANG_RPC_CLIENT_H

#include "rpc.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RPC_RETRY_FAST_MS 300U
#define RPC_RETRY_ACCEPTED_MS 1000U
#define RPC_MAX_FAST_RETRIES 4U
#define RPC_CLIENT_STOP_SLOT (RPC_CH_CONTROL + 1U)
#define RPC_CLIENT_SLOTS (RPC_CLIENT_STOP_SLOT + 1U)

typedef struct {
    uint16_t sequence;
    uint8_t payload[RPC_PAYLOAD_SIZE];
    uint32_t sent_at;
    uint8_t retries;
    bool pending;
    bool accepted;
} RpcPending;

typedef struct {
    uint8_t board;
    uint8_t generation;
    uint16_t next_sequence;
    uint32_t nonce;
    uint32_t last_seen;
    bool connected;
    RpcPending requests[RPC_CLIENT_SLOTS];
} RpcClient;

typedef struct {
    uint16_t sequence;
    RpcChannel channel;
    RpcPhase phase;
    RpcResult result;
    uint8_t payload[RPC_PAYLOAD_SIZE];
} RpcClientEvent;

typedef enum {
    RPC_RETRY_IDLE,
    RPC_RETRY_SEND,
    RPC_RETRY_EXPIRED
} RpcRetry;

void RpcClient_Init(RpcClient *client, uint8_t board, uint32_t nonce, uint32_t now);
void RpcClient_Hello(const RpcClient *client, uint8_t payload[RPC_PAYLOAD_SIZE]);
bool RpcClient_AcceptHello(RpcClient *client, const uint8_t payload[RPC_PAYLOAD_SIZE],
                           uint32_t now);
RpcResult RpcClient_Request(RpcClient *client, RpcChannel channel,
                            const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now,
                            uint32_t *identifier);
bool RpcClient_Receive(RpcClient *client, uint32_t identifier,
                       const uint8_t payload[RPC_PAYLOAD_SIZE], uint32_t now,
                       RpcClientEvent *event);
/* Take a due retry only when the transport can queue it. On expiry, the slot
 * remains readable so the caller can report its failure and cancel it. */
RpcRetry RpcClient_Retry(RpcClient *client, unsigned slot, uint32_t now,
                         uint32_t *identifier, uint8_t payload[RPC_PAYLOAD_SIZE]);
bool RpcClient_TimedOut(const RpcClient *client, uint32_t now);
void RpcClient_CancelChannel(RpcClient *client, RpcChannel channel);
void RpcClient_CancelMotion(RpcClient *client, uint8_t mask);
void RpcClient_CancelAll(RpcClient *client);
uint8_t RpcClient_BusyMask(const RpcClient *client);

#ifdef __cplusplus
}
#endif
#endif
