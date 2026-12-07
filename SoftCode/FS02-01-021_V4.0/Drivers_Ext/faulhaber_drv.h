#ifndef FAULHABER_DRV_H
#define FAULHABER_DRV_H

#include "can_link.h"

void Faulhaber_Init(void);
void Faulhaber_Start(RpcChannel channel);
void Faulhaber_OnCan1Rx(const CAN_RxHeaderTypeDef *header, const uint8_t data[8]);
bool Faulhaber_Homed(RpcChannel channel);
bool Faulhaber_SwitchActive(RpcChannel channel);
RpcResult Faulhaber_CheckRequest(RpcChannel channel, const uint8_t request[RPC_PAYLOAD_SIZE]);
RpcResult Faulhaber_Execute(RpcChannel channel, const uint8_t request[RPC_PAYLOAD_SIZE],
                            uint8_t reply[RPC_PAYLOAD_SIZE]);

void Faulhaber_Abort(RpcChannel channel);
void Faulhaber_Resume(RpcChannel channel);
RpcResult Faulhaber_Halt(RpcChannel channel);
RpcResult Faulhaber_Recover(RpcChannel channel);

#endif
