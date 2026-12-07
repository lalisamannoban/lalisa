#ifndef FUSANG_RPC_WORK_H
#define FUSANG_RPC_WORK_H

#include "can_link.h"
#include <string.h>

/* All operations on a mailbox are serialized by PRIMASK. */
typedef struct {
    uint32_t command_token;
    uint32_t recovery_token;
    uint8_t request[RPC_PAYLOAD_SIZE];
    bool stop_pending;
    bool executing;
} RpcWork;

typedef enum { WORK_NONE, WORK_COMMAND, WORK_STOP, WORK_RECOVER } RpcWorkKind;

static inline bool RpcWork_Busy(const RpcWork *work)
{
    return work->executing || work->stop_pending || work->command_token != 0U ||
           work->recovery_token != 0U;
}

static inline void RpcWork_Post(RpcWork *work, const uint8_t *request)
{
    memcpy(work->request, request, RPC_PAYLOAD_SIZE);
    work->command_token = CanLink_DispatchToken();
}

static inline void RpcWork_Stop(RpcWork *work)
{
    work->command_token = 0U;
    work->recovery_token = 0U;
    work->stop_pending = true;
}

static inline RpcWorkKind RpcWork_Take(RpcWork *work, uint32_t *token, uint8_t *request)
{
    RpcWorkKind kind;
    if (work->stop_pending) {
        work->stop_pending = false;
        kind = WORK_STOP;
    } else if (work->recovery_token != 0U) {
        *token = work->recovery_token;
        kind = WORK_RECOVER;
    } else if (work->command_token != 0U) {
        memcpy(request, work->request, RPC_PAYLOAD_SIZE);
        *token = work->command_token;
        work->command_token = 0U;
        kind = WORK_COMMAND;
    } else {
        return WORK_NONE;
    }
    work->executing = true;
    return kind;
}

static inline void RpcWork_Complete(RpcChannel channel, uint32_t token, uint8_t *reply,
                                    RpcResult result)
{
    if (result != RPC_OK) {
        BoardState state;
        CanLink_GetBoardState(&state);
        memset(reply, 0, RPC_PAYLOAD_SIZE);
        reply[2] = (uint8_t)result;
        reply[3] = (uint8_t)state.state;
        reply[4] = state.fault;
    }
    (void)CanLink_PublishChannel(channel, token, reply, result == RPC_OK ? RPC_COMPLETED : RPC_FAILED);
}

#endif
