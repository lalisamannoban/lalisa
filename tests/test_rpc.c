#include "../Shared/protocol/rpc.h"
#include <assert.h>
#include <string.h>

static void check_identifiers(void)
{
    uint8_t board, generation;
    uint16_t sequence;
    uint32_t id = Rpc_Identifier(RPC_BOARD_SLAVE, 0xA6U, 0x1234U, true);
    assert(id == 0x19234A62UL);
    assert(Rpc_DecodeIdentifier(id, true, &board, &generation, &sequence));
    assert(board == 2U && generation == 0xA6U && sequence == 0x1234U);
    assert(!Rpc_DecodeIdentifier(id, false, &board, &generation, &sequence));
    assert(!Rpc_DecodeIdentifier(id | 0x20000000UL, true, &board, &generation, &sequence));
    assert(!Rpc_DecodeIdentifier(id & ~RPC_MARKER, true, &board, &generation, &sequence));
}

static void check_parallel_and_cache(void)
{
    RpcServer server;
    uint8_t requests[4][8] = {
        {CMD_X_MOVE_REL, 1}, {CMD_Y_HOME, 2}, {CMD_Z_MOVE_REL, 3}, {CMD_GRIP_CLAMP, 4}
    };
    uint8_t accepted[4][8];
    uint8_t control[8] = {CMD_STATUS};
    uint8_t completed[8] = {0, CMD_STATUS, 1, 2, 3, 4, 5, 6};
    uint8_t out[8];
    uint16_t seq;
    unsigned ch;
    Rpc_Init(&server, RPC_BOARD_MASTER, 1U, 100U);
    assert(!Rpc_Receive(&server, 1U, 1U, requests[0], RPC_CH_X, 100U, out));
    assert(out[0] == RPC_REJECTED && out[2] == RPC_STALE);
    assert(!Rpc_Connect(&server, 1U, 9U, 100U));
    for (ch = 0U; ch < RPC_MOTION_CHANNELS; ++ch) {
        assert(Rpc_Receive(&server, 9U, (uint16_t)(ch + 1U), requests[ch],
                           (RpcChannel)ch, 101U, accepted[ch]));
        assert(accepted[ch][0] == RPC_ACCEPTED && Rpc_HasActiveChannel(&server, (RpcChannel)ch));
        Rpc_EndDispatch(&server);
    }
    assert(Rpc_BusyMask(&server) == 0x0FU);
    assert(!Rpc_Receive(&server, 9U, 5U, requests[2], RPC_CH_Z, 102U, out));
    assert(out[0] == RPC_REJECTED && out[2] == RPC_BUSY);
    assert(Rpc_Receive(&server, 9U, 6U, control, RPC_CH_CONTROL, 103U, out));
    Rpc_CompleteDispatch(&server, completed, out);
    Rpc_EndDispatch(&server);
    assert(out[0] == RPC_COMPLETED && memcmp(&out[1], &completed[1], 7U) == 0);
    assert(!Rpc_Receive(&server, 9U, 6U, control, RPC_CH_CONTROL, 104U, out));
    assert(out[0] == RPC_COMPLETED);

    control[0] = CMD_RECOVER;
    assert(Rpc_Receive(&server, 9U, 7U, control, RPC_CH_CONTROL, 105U, out));
    assert(Rpc_DeferControl(&server));
    Rpc_EndDispatch(&server);
    control[0] = CMD_STATUS;
    for (seq = 8U; seq < 4U * RPC_CACHE_SIZE; ++seq) {
        assert(Rpc_Receive(&server, 9U, seq, control, RPC_CH_CONTROL, 105U, out));
        Rpc_CompleteDispatch(&server, completed, out);
        Rpc_EndDispatch(&server);
    }
    assert(Rpc_CancelChannel(&server, RPC_CH_CONTROL, RPC_CANCELLED, &seq, out));
    assert(seq == 7U && out[1] == CMD_RECOVER && out[2] == RPC_CANCELLED);
    for (ch = 0U; ch < RPC_MOTION_CHANNELS; ++ch) {
        assert(!Rpc_Receive(&server, 9U, (uint16_t)(ch + 1U), requests[ch],
                            (RpcChannel)ch, 106U, out));
        assert(memcmp(out, accepted[ch], 8U) == 0);
        requests[ch][7] = 1U;
        assert(!Rpc_Receive(&server, 9U, (uint16_t)(ch + 1U), requests[ch],
                            (RpcChannel)ch, 106U, out));
        assert(out[0] == RPC_REJECTED && out[2] == RPC_BAD_COMMAND);
        requests[ch][7] = 0U;
    }
    assert(!Rpc_Receive(&server, 9U, 5U, requests[2], RPC_CH_Z, 106U, out));
    assert(out[2] == RPC_STALE);

    assert(Rpc_PublishChannel(&server, RPC_CH_Z, completed, RPC_PROGRESS, &seq, out));
    assert(seq == 3U && out[0] == RPC_PROGRESS && out[1] == CMD_Z_MOVE_REL);
    assert(!Rpc_Receive(&server, 9U, 3U, requests[2], RPC_CH_Z, 107U, out));
    assert(out[0] == RPC_ACCEPTED);
    assert(Rpc_PublishChannel(&server, RPC_CH_Z, completed, RPC_COMPLETED, &seq, out));
    assert(seq == 3U && out[0] == RPC_COMPLETED && out[1] == CMD_Z_MOVE_REL);
    assert(!Rpc_Receive(&server, 9U, 3U, requests[2], RPC_CH_Z, 107U, out));
    assert(out[0] == RPC_COMPLETED);
    assert(Rpc_CancelChannel(&server, RPC_CH_GRIP, RPC_CANCELLED, &seq, out));
    assert(seq == 4U && out[0] == RPC_FAILED && out[1] == CMD_GRIP_CLAMP && out[2] == RPC_CANCELLED);
    assert(!Rpc_Receive(&server, 9U, 4U, requests[3], RPC_CH_GRIP, 107U, out));
    assert(out[0] == RPC_FAILED && Rpc_BusyMask(&server) == (RPC_MASK_X | RPC_MASK_Y));
    assert(!Rpc_CancelChannel(&server, RPC_CH_GRIP, RPC_CANCELLED, &seq, out));
    assert(Rpc_Receive(&server, 9U, 64U, requests[2], RPC_CH_Z, 108U, out));
    Rpc_RejectDispatch(&server, RPC_RANGE, out);
    Rpc_EndDispatch(&server);
    assert(out[0] == RPC_REJECTED && out[2] == RPC_RANGE);
    assert(!Rpc_HasActiveChannel(&server, RPC_CH_Z));
}

static void check_wrap_and_watchdog(void)
{
    RpcServer server;
    uint8_t status[8] = {CMD_STATUS};
    uint8_t response[8];
    uint32_t now = UINT32_MAX - 100U;
    Rpc_Init(&server, RPC_BOARD_MASTER, 7U, now);
    assert(!Rpc_Connect(&server, 0U, 7U, now));
    assert(!server.connected);
    assert(!Rpc_Connect(&server, 1U, 7U, now));
    assert(Rpc_Receive(&server, 7U, 32767U, status, RPC_CH_CONTROL, now, response));
    Rpc_EndDispatch(&server);
    assert(Rpc_Receive(&server, 7U, 1U, status, RPC_CH_CONTROL, now, response));
    Rpc_EndDispatch(&server);
    assert(!Rpc_Receive(&server, 7U, 0U, status, RPC_CH_CONTROL, now, response));
    assert(response[2] == RPC_STALE);
    assert(!Rpc_Receive(&server, 7U, 16385U, status, RPC_CH_CONTROL, now, response));
    assert(response[2] == RPC_STALE);
    assert(!Rpc_Receive(&server, 6U, 2U, status, RPC_CH_CONTROL, now, response));
    assert(response[2] == RPC_STALE);
    assert(!Rpc_Contact(&server, 6U, now));
    assert(Rpc_Contact(&server, 7U, now));
    assert(!Rpc_Connect(&server, 1U, 7U, now + 1500U));
    assert(!Rpc_Receive(&server, 7U, 1U, status, RPC_CH_CONTROL, now + 1500U, response));
    assert(!Rpc_CheckTimeout(&server, now + 1999U));
    assert(Rpc_CheckTimeout(&server, now + 2000U));
    assert(!Rpc_CheckTimeout(&server, now + 2001U));
    assert(!Rpc_Contact(&server, 7U, now + 2001U));
    assert(Rpc_Connect(&server, 2U, 8U, now + 2001U));
    assert(!Rpc_Receive(&server, 7U, 2U, status, RPC_CH_CONTROL, now + 2001U, response));
    assert(response[2] == RPC_STALE);
    assert(Rpc_Receive(&server, 8U, 1U, status, RPC_CH_CONTROL, now + 2001U, response));
}

int main(void)
{
    check_identifiers();
    check_parallel_and_cache();
    check_wrap_and_watchdog();
    return 0;
}
