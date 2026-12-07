#ifndef RS485_SLAVE_H
#define RS485_SLAVE_H

#include "modbus_rtu.h"

void Rs485Slave_Init(void);
void Rs485Slave_OnUartIdle(void);
RpcResult Rs485Slave_ReadRegs(uint8_t addr, uint16_t reg, uint16_t count, uint16_t *out,
                       uint32_t timeout);
RpcResult Rs485Slave_WriteReg(uint8_t addr, uint16_t reg, uint16_t value, uint32_t timeout);
RpcResult Rs485Slave_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *values,
                        uint16_t count, uint32_t timeout);

#endif
