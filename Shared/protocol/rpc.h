#ifndef FUSANG_RPC_H
#define FUSANG_RPC_H

#include "commands.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RPC_VERSION 2U
#define RPC_MARKER 0x10000000UL
#define RPC_REPLY_BIT 0x08000000UL
#define RPC_SEQUENCE_MASK 0x7FFFU
#define RPC_HELLO_REQUEST 0x700U
#define RPC_HELLO_REPLY 0x710U
#define RPC_CACHE_SIZE 16U
#define RPC_HEARTBEAT_MS 250U
#define RPC_TIMEOUT_MS 2000U
#define RPC_RECOVERY_TIMEOUT_MS 8000U
#define RPC_PAYLOAD_SIZE 8U

typedef enum {
    RPC_ACCEPTED = 0xA0,
    RPC_COMPLETED = 0xA1,
    RPC_REJECTED = 0xA2,
    RPC_FAILED = 0xA3,
    RPC_PROGRESS = 0xA4,
    RPC_HEARTBEAT = 0xF8
} RpcPhase;

typedef enum {
    RPC_OK = 0,
    RPC_BUSY = 1,
    RPC_NOT_READY = 2,
    RPC_RANGE = 3,
    RPC_FAULT_LOCKED = 4,
    RPC_BAD_COMMAND = 5,
    RPC_STALE = 6,
    RPC_CANCELLED = 7,
    RPC_TIMEOUT = 8,
    RPC_DRIVE_ERROR = 9,
    RPC_LIMIT_HIT = 10
} RpcResult;

typedef struct {
    uint16_t sequence;
    RpcChannel channel;
    uint8_t payload[RPC_PAYLOAD_SIZE];
    uint8_t response[RPC_PAYLOAD_SIZE];
    bool valid;
} RpcRecord;

typedef struct {
    uint8_t board;
    uint8_t generation;
    uint8_t state;
    uint8_t fault;
    uint8_t next_cache;
    int8_t active[RPC_MOTION_CHANNELS];
    int8_t dispatching;
    int8_t deferred_control;
    uint16_t newest_sequence;
    uint32_t client_nonce;
    uint32_t last_contact_ms;
    bool connected;
    bool timeout_reported;
    RpcRecord records[RPC_CACHE_SIZE];
} RpcServer;

uint32_t Rpc_Identifier(uint8_t board, uint8_t generation, uint16_t sequence, bool reply);
bool Rpc_DecodeIdentifier(uint32_t identifier, bool reply, uint8_t *board,
                          uint8_t *generation, uint16_t *sequence);
void Rpc_Init(RpcServer *server, uint8_t board, uint8_t generation, uint32_t now);
/* Returns true for replacement of a previously connected session. */
bool Rpc_Connect(RpcServer *server, uint32_t nonce, uint8_t generation, uint32_t now);

/* Serialize receive and dispatch. A false result is ready to send as-is. */
bool Rpc_Receive(RpcServer *server, uint8_t generation, uint16_t sequence,
                 const uint8_t payload[RPC_PAYLOAD_SIZE], RpcChannel channel, uint32_t now,
                 uint8_t response[RPC_PAYLOAD_SIZE]);
void Rpc_RejectDispatch(RpcServer *server, RpcResult reason, uint8_t response[RPC_PAYLOAD_SIZE]);
void Rpc_CompleteDispatch(RpcServer *server, const uint8_t payload[RPC_PAYLOAD_SIZE],
                          uint8_t response[RPC_PAYLOAD_SIZE]);
void Rpc_EndDispatch(RpcServer *server);
/* One deferred control reply can be pinned without blocking synchronous controls. */
bool Rpc_DeferControl(RpcServer *server);
bool Rpc_PublishChannel(RpcServer *server, RpcChannel channel,
                        const uint8_t payload[RPC_PAYLOAD_SIZE], RpcPhase phase,
                        uint16_t *sequence, uint8_t response[RPC_PAYLOAD_SIZE]);
bool Rpc_CancelChannel(RpcServer *server, RpcChannel channel, RpcResult reason,
                       uint16_t *sequence, uint8_t response[RPC_PAYLOAD_SIZE]);
bool Rpc_HasActiveChannel(const RpcServer *server, RpcChannel channel);
uint8_t Rpc_BusyMask(const RpcServer *server);
bool Rpc_Contact(RpcServer *server, uint8_t generation, uint32_t now);
bool Rpc_CheckTimeout(RpcServer *server, uint32_t now);

#ifdef __cplusplus
}
#endif
#endif
