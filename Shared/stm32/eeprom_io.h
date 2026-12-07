#ifndef FUSANG_EEPROM_IO_H
#define FUSANG_EEPROM_IO_H

#include "i2c.h"
#include "cmsis_os2.h"
#include <stdbool.h>

#define M24C64_ADDRESS 0xA0U
#define M24C64_CAPACITY 8192U
#define M24C64_PAGE_SIZE 32U
#define M24C64_TIMEOUT_MS 5U

/* Board implementation serializes access when multiple workers share I2C1. */
bool M24C64_Read(uint16_t address, uint8_t *data, uint16_t size);
bool M24C64_Write(uint16_t address, uint8_t *data, uint16_t size);

static inline bool Eeprom_ReadRaw(uint16_t address, uint8_t *data, uint16_t size)
{
    return size != 0U && (uint32_t)address + size <= M24C64_CAPACITY &&
           HAL_I2C_Mem_Read(&hi2c1, M24C64_ADDRESS, address, I2C_MEMADD_SIZE_16BIT,
                            data, size, M24C64_TIMEOUT_MS) == HAL_OK;
}

static inline bool Eeprom_WriteRaw(uint16_t address, uint8_t *data, uint16_t size)
{
    if (size == 0U || (uint32_t)address + size > M24C64_CAPACITY) return false;
    while (size != 0U) {
        uint16_t chunk = M24C64_PAGE_SIZE - (address % M24C64_PAGE_SIZE);
        if (chunk > size) chunk = size;
        if (HAL_I2C_Mem_Write(&hi2c1, M24C64_ADDRESS, address, I2C_MEMADD_SIZE_16BIT,
                              data, chunk, M24C64_TIMEOUT_MS) != HAL_OK) return false;
        /* tW is up to 5 ms. The extra tick covers delay quantization. */
        osDelay(6U);
        address += chunk;
        data += chunk;
        size -= chunk;
    }
    return true;
}

#endif
