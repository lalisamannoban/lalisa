#include "../Shared/protocol/client.h"
#include <assert.h>
#include <string.h>

static void connect_peer(RpcClient *client)
{
    uint8_t hello[8];
    const uint8_t request[8] = {0x12, 0x34, 0x56, 0x78, RPC_VERSION};
    const uint8_t response[8] = {0x12, 0x34, 0x56, 0x78, 7, 0, 0, RPC_VERSION};
    RpcClient_Init(client, RPC_BOARD_SLAVE, 0x12345678UL, 0U);
    RpcClient_Hello(client, hello);
    assert(memcmp(hello, request, 8U) == 0);
    hello[7] = RPC_VERSION;
    hello[4] = 0U;
    assert(!RpcClient_AcceptHello(client, hello, 1U));
    assert(RpcClient_AcceptHello(client, response, 2U));
}

static uint32_t reply_of(uint32_t id)
{
    return id | RPC_REPLY_BIT;
}

static void check_parallel(void)
{
    RpcClient client;
    RpcClientEvent event;
    uint8_t z[8] = {CMD_Z_MOVE_REL, 1};
    uint8_t grip[8] = {CMD_GRIP_ROTATE_REL, 2};
    uint8_t status[8] = {CMD_STATUS};
    uint8_t stop[8] = {CMD_STOP, RPC_MASK_Z};
    uint8_t response[8] = {RPC_ACCEPTED, CMD_Z_MOVE_REL};
    uint8_t repeat[8];
    uint32_t zid, gid, sid, stopid, retry_id;
    unsigned attempt;

    connect_peer(&client);
    client.next_sequence = 32766U;
    assert(RpcClient_Request(&client, RPC_CH_Z, z, 10U, &zid) == RPC_OK);
    assert(RpcClient_Request(&client, RPC_CH_GRIP, grip, 20U, &gid) == RPC_OK);
    assert(client.requests[RPC_CH_Z].sequence == 32767U &&
           client.requests[RPC_CH_GRIP].sequence == 1U);
    assert(RpcClient_Request(&client, RPC_CH_Z, z, 21U, &retry_id) == RPC_BUSY);
    assert(RpcClient_Request(&client, RPC_CH_CONTROL, status, 22U, &sid) == RPC_OK);
    assert(RpcClient_Request(&client, RPC_CH_CONTROL, stop, 23U, &stopid) == RPC_OK);
    assert(sid != stopid);
    assert(RpcClient_BusyMask(&client) == (RPC_MASK_Z | RPC_MASK_GRIP));

    assert(!RpcClient_Receive(&client, reply_of(gid), response, 90U, &event));
    assert(!RpcClient_Receive(&client, reply_of(zid ^ 0x10U), response, 90U, &event));
    assert(!RpcClient_Receive(&client, zid, response, 90U, &event));
    assert(RpcClient_Receive(&client, reply_of(zid), response, 100U, &event));
    assert(event.channel == RPC_CH_Z && event.phase == RPC_ACCEPTED);
    assert(RpcClient_Retry(&client, RPC_CH_Z, 1099U, &retry_id, repeat) == RPC_RETRY_IDLE);
    assert(RpcClient_Retry(&client, RPC_CH_Z, 1100U, &retry_id, repeat) == RPC_RETRY_SEND);
    assert(retry_id == zid && memcmp(z, repeat, 8U) == 0);

    assert(RpcClient_Retry(&client, RPC_CH_GRIP, 319U, &retry_id, repeat) == RPC_RETRY_IDLE);
    for (attempt = 1U; attempt <= RPC_MAX_FAST_RETRIES; ++attempt) {
        assert(RpcClient_Retry(&client, RPC_CH_GRIP, 20U + attempt * 300U,
                              &retry_id, repeat) == RPC_RETRY_SEND);
        assert(retry_id == gid && memcmp(grip, repeat, 8U) == 0);
    }
    assert(RpcClient_Retry(&client, RPC_CH_GRIP, 1520U, &retry_id, repeat) == RPC_RETRY_EXPIRED);
    response[0] = RPC_COMPLETED;
    response[1] = CMD_GRIP_ROTATE_REL;
    response[3] = 0xAAU;
    assert(RpcClient_Receive(&client, reply_of(gid), response, 1530U, &event));
    assert(event.sequence == 1U && event.channel == RPC_CH_GRIP && event.result == RPC_OK);
    assert(event.payload[3] == 0xAAU && RpcClient_BusyMask(&client) == RPC_MASK_Z);
    assert(!RpcClient_Receive(&client, reply_of(gid), response, 1531U, &event));

    RpcClient_CancelChannel(&client, RPC_CH_Z);
    assert(RpcClient_BusyMask(&client) == 0U);
    assert(client.requests[RPC_CLIENT_STOP_SLOT].pending && client.requests[RPC_CH_CONTROL].pending);
    response[1] = CMD_STOP;
    assert(RpcClient_Receive(&client, reply_of(stopid), response, 1532U, &event));
    response[0] = RPC_REJECTED;
    response[1] = CMD_STATUS;
    response[2] = RPC_BUSY;
    assert(RpcClient_Receive(&client, reply_of(sid), response, 1533U, &event));
    assert(event.phase == RPC_REJECTED && event.result == RPC_BUSY);

    assert(RpcClient_Request(&client, RPC_CH_Z, z, 1534U, &zid) == RPC_OK);
    assert(RpcClient_Request(&client, RPC_CH_GRIP, grip, 1534U, &gid) == RPC_OK);
    RpcClient_CancelMotion(&client, RPC_MASK_GRIP);
    assert(RpcClient_BusyMask(&client) == RPC_MASK_Z);
    assert(RpcClient_Request(&client, RPC_CH_GRIP, grip, 1534U, &gid) == RPC_OK);
    RpcClient_CancelMotion(&client, 0U);
    assert(RpcClient_BusyMask(&client) == 0U);
    assert(RpcClient_Request(&client, RPC_CH_CONTROL, status, 1535U, &sid) == RPC_OK);
    RpcClient_CancelAll(&client);
    assert(!client.requests[RPC_CH_CONTROL].pending);
    assert(!RpcClient_TimedOut(&client, 3532U));
    assert(RpcClient_TimedOut(&client, 3533U));
}

int main(void)
{
    check_parallel();
    return 0;
}
