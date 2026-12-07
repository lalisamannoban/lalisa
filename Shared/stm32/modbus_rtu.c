#include "modbus_rtu.h"
#include "cmsis_os2.h"
#include <string.h>

#define RTU_MAX_REGS 16U
#define RTU_FRAME_SIZE (9U + 2U * RTU_MAX_REGS)
#define RTU_GAP_MS 3U
#define RTU_RETRIES 2U

typedef enum { RTU_IDLE, RTU_TX, RTU_RX, RTU_RECEIVED, RTU_ERROR } RtuState;

static UART_HandleTypeDef *port;
static GPIO_TypeDef *de_port;
static uint16_t de_pin;
static uint8_t tx[RTU_FRAME_SIZE];
static uint8_t rx[RTU_FRAME_SIZE];
static volatile RtuState state;
static volatile bool cancelled;
static volatile uint16_t received;
static uint32_t last_frame;

void ModbusRtu_Init(UART_HandleTypeDef *uart, GPIO_TypeDef *direction_port, uint16_t direction_pin)
{
    port = uart;
    de_port = direction_port;
    de_pin = direction_pin;
    HAL_GPIO_WritePin(de_port, de_pin, GPIO_PIN_RESET);
}

void ModbusRtu_Cancel(void)
{
    cancelled = true;
}

void ModbusRtu_Resume(void)
{
    cancelled = false;
}

bool ModbusRtu_Cancelled(void)
{
    return cancelled;
}

uint16_t ModbusRtu_Crc16(const uint8_t *data, unsigned size)
{
    uint16_t crc = 0xFFFFU;
    while (size-- != 0U) {
        unsigned bit;
        crc ^= *data++;
        for (bit = 0U; bit < 8U; ++bit) {
            uint16_t feedback = (crc & 1U) ? 0xA001U : 0U;
            crc = (uint16_t)((crc >> 1) ^ feedback);
        }
    }
    return crc;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart != port || state != RTU_TX) return;
    /* HAL calls this on UART TC, after the last stop bit has left the pin. */
    HAL_GPIO_WritePin(de_port, de_pin, GPIO_PIN_RESET);
    state = RTU_RX;
    if (HAL_UARTEx_ReceiveToIdle_DMA(uart, rx, sizeof(rx)) != HAL_OK) {
        state = RTU_ERROR;
    } else {
        __HAL_DMA_DISABLE_IT(uart->hdmarx, DMA_IT_HT);
    }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart == port && state == RTU_RX && HAL_UARTEx_GetRxEventType(uart) != HAL_UART_RXEVENT_HT) {
        received = size;
        state = RTU_RECEIVED;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == port && state != RTU_IDLE) {
        HAL_GPIO_WritePin(de_port, de_pin, GPIO_PIN_RESET);
        state = RTU_ERROR;
    }
}

static RpcResult interrupted(bool (*switch_hit)(void))
{
    if (cancelled) return RPC_CANCELLED;
    return switch_hit != NULL && switch_hit() ? RPC_LIMIT_HIT : RPC_OK;
}

static RpcResult exchange(uint16_t tx_size, uint32_t timeout, bool (*switch_hit)(void))
{
    uint32_t start, irq;
    RtuState final_state;
    RpcResult interruption;

    while (HAL_GetTick() - last_frame < RTU_GAP_MS) {
        interruption = interrupted(switch_hit);
        if (interruption != RPC_OK) return interruption;
        osDelay(1U);
    }
    irq = __get_PRIMASK();
    __disable_irq();
    interruption = interrupted(switch_hit);
    if (interruption != RPC_OK) {
        __set_PRIMASK(irq);
        return interruption;
    }
    state = RTU_TX;
    received = 0U;
    __HAL_UART_CLEAR_OREFLAG(port);
    HAL_GPIO_WritePin(de_port, de_pin, GPIO_PIN_SET);
    if (HAL_UART_Transmit_DMA(port, tx, tx_size) != HAL_OK) state = RTU_ERROR;
    __set_PRIMASK(irq);

    start = HAL_GetTick();
    do {
        final_state = state;
        if (final_state == RTU_RECEIVED || final_state == RTU_ERROR) break;
        /* Even on STOP, let an in-flight request finish driving the wire. */
        if (final_state != RTU_TX && interrupted(switch_hit) != RPC_OK) break;
        osDelay(1U);
    } while (HAL_GetTick() - start < timeout);

    state = RTU_IDLE;
    if (final_state != RTU_RECEIVED) {
        (void)HAL_UART_Abort(port);
        HAL_GPIO_WritePin(de_port, de_pin, GPIO_PIN_RESET);
    }
    last_frame = HAL_GetTick();
    interruption = interrupted(switch_hit);
    if (interruption != RPC_OK) return interruption;
    if (final_state == RTU_RECEIVED) return RPC_OK;
    return final_state == RTU_ERROR ? RPC_DRIVE_ERROR : RPC_TIMEOUT;
}

static RpcResult request(uint8_t addr, uint8_t function, uint16_t reg, uint16_t argument,
                         const uint16_t *values, uint16_t *out, uint32_t timeout, bool retry,
                         bool (*switch_hit)(void))
{
    uint16_t length = 6U;
    uint16_t crc;
    unsigned attempt, i;
    RpcResult result = RPC_DRIVE_ERROR;

    if (addr == 0U || addr > 247U || timeout == 0U) return RPC_RANGE;
    if (function != 6U && (argument == 0U || argument > RTU_MAX_REGS ||
                           (uint32_t)reg + argument > 0x10000UL)) return RPC_RANGE;
    tx[0] = addr;
    tx[1] = function;
    Cmd_WriteBe16(&tx[2], reg);
    Cmd_WriteBe16(&tx[4], argument);
    if (function == 16U) {
        tx[length++] = (uint8_t)(2U * argument);
        for (i = 0U; i < argument; ++i, length += 2U) Cmd_WriteBe16(&tx[length], values[i]);
    }
    crc = ModbusRtu_Crc16(tx, length);
    tx[length++] = (uint8_t)crc;
    tx[length++] = (uint8_t)(crc >> 8);

    for (attempt = 0U; attempt <= (retry ? RTU_RETRIES : 0U); ++attempt) {
        result = exchange(length, timeout, switch_hit);
        if (result == RPC_CANCELLED || result == RPC_LIMIT_HIT) return result;
        if (result != RPC_OK) continue;
        result = RPC_DRIVE_ERROR;
        if (received < 5U || rx[0] != addr) continue;
        crc = ModbusRtu_Crc16(rx, received - 2U);
        if (rx[received - 2U] != (uint8_t)crc || rx[received - 1U] != (uint8_t)(crc >> 8))
            continue;
        if (rx[1] == (function | 0x80U) && received == 5U) return RPC_DRIVE_ERROR;
        if (rx[1] != function) continue;
        if (function == 3U) {
            if (rx[2] != 2U * argument || received != 5U + 2U * argument) continue;
            for (i = 0U; i < argument; ++i) out[i] = Cmd_ReadBe16(&rx[3U + 2U * i]);
        } else if (received != 8U || memcmp(&rx[2], &tx[2], 4U) != 0) {
            continue;
        }
        return RPC_OK;
    }
    return result;
}

RpcResult ModbusRtu_ReadRegs(uint8_t addr, uint16_t reg, uint16_t count, uint16_t *out,
                            uint32_t timeout)
{
    return request(addr, 3U, reg, count, NULL, out, timeout, true, NULL);
}

RpcResult ModbusRtu_ReadGuarded(uint8_t addr, uint16_t reg, uint16_t *out,
                               uint32_t timeout, bool (*switch_hit)(void))
{
    return request(addr, 3U, reg, 1U, NULL, out, timeout, true, switch_hit);
}

RpcResult ModbusRtu_WriteReg(uint8_t addr, uint16_t reg, uint16_t value, uint32_t timeout,
                            bool retry)
{
    return request(addr, 6U, reg, value, NULL, NULL, timeout, retry, NULL);
}

RpcResult ModbusRtu_WriteRegs(uint8_t addr, uint16_t reg, const uint16_t *values,
                             uint16_t count, uint32_t timeout, bool retry)
{
    return request(addr, 16U, reg, count, values, NULL, timeout, retry, NULL);
}
