#include "rs485_slave.h"
#include "usart.h"

void Rs485Slave_Init(void)
{
    ModbusRtu_Init(&huart3, RS485_EN_GPIO_Port, RS485_EN_Pin);
}

void Rs485Slave_OnUartIdle(void)
{
    /* ReceiveToIdle DMA dispatches IDLE, UART errors and TX complete here. */
    HAL_UART_IRQHandler(&huart3);
}

RpcResult Rs485Slave_ReadRegs(uint8_t addr, uint16_t reg, uint16_t count, uint16_t *out,
                       uint32_t timeout)
{
    return ModbusRtu_ReadRegs(addr, reg, count, out, timeout);
}

RpcResult Rs485Slave_WriteReg(uint8_t addr, uint16_t reg, uint16_t value, uint32_t timeout)
{
    return ModbusRtu_WriteReg(addr, reg, value, timeout, true);
}

RpcResult Rs485Slave_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *values,
                        uint16_t count, uint32_t timeout)
{
    return ModbusRtu_WriteRegs(addr, reg, values, count, timeout, true);
}
