#ifndef HL_GRIPPER_H
#define HL_GRIPPER_H

#include "rpc.h"

void HlGripper_Start(void);
bool HlGripper_Initialized(void);
RpcResult HlGripper_CheckRequest(const uint8_t request[RPC_PAYLOAD_SIZE]);
RpcResult HlGripper_Execute(const uint8_t request[RPC_PAYLOAD_SIZE],
                             uint8_t reply[RPC_PAYLOAD_SIZE]);

void HlGripper_Abort(void);
RpcResult HlGripper_Halt(void);
RpcResult HlGripper_Recover(void);

#endif
