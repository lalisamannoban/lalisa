#ifndef LEADSHINE_X_H
#define LEADSHINE_X_H

#include "rpc.h"

void LeadshineX_LoadParams(void);
bool LeadshineX_Homed(void);
bool LeadshineX_SwitchActive(void);
RpcResult LeadshineX_CheckRequest(const uint8_t request[RPC_PAYLOAD_SIZE]);
RpcResult LeadshineX_Execute(const uint8_t request[RPC_PAYLOAD_SIZE],
                             uint8_t reply[RPC_PAYLOAD_SIZE]);

/* RequestStop only signals cancellation. XAxisTask owns the wire. */
void LeadshineX_RequestStop(void);
RpcResult LeadshineX_Halt(void);
RpcResult LeadshineX_Recover(void);

#endif
