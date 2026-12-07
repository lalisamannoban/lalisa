#ifndef FUSANG_MODBUS_RTU_H
#define FUSANG_MODBUS_RTU_H

#include "stm32f4xx_hal.h"
#include "rpc.h"

/* One UART and one caller task per board. Cancellation is ISR-safe. */
void ModbusRtu_Init(UART_HandleTypeDef *uart, GPIO_TypeDef *direction_port, uint16_t direction_pin);
void ModbusRtu_Cancel(void);
void ModbusRtu_Resume(void);
bool ModbusRtu_Cancelled(void);
uint16_t ModbusRtu_Crc16(const uint8_t *data, unsigned size);
RpcResult ModbusRtu_ReadRegs(uint8_t addr, uint16_t reg, uint16_t count, uint16_t *out,
                            uint32_t timeout);
/* Interrupt a status read during switch-guarded motion. */
RpcResult ModbusRtu_ReadGuarded(uint8_t addr, uint16_t reg, uint16_t *out,
                               uint32_t timeout, bool (*switch_hit)(void));
RpcResult ModbusRtu_WriteReg(uint8_t addr, uint16_t reg, uint16_t value, uint32_t timeout,
                            bool retry);
RpcResult ModbusRtu_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *values,
                             uint16_t count, uint32_t timeout, bool retry);

#endif
