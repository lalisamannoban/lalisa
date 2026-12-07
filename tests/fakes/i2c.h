#ifndef TEST_I2C_H
#define TEST_I2C_H

#include "stm32f4xx_hal.h"

typedef struct I2C_HandleTypeDef I2C_HandleTypeDef;
extern I2C_HandleTypeDef hi2c1;
#define I2C_MEMADD_SIZE_16BIT 2U

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *handle, uint16_t device, uint16_t address,
                                  uint16_t addr_size, uint8_t *data, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *handle, uint16_t device, uint16_t address,
                                   uint16_t addr_size, uint8_t *data, uint16_t size, uint32_t timeout);

#endif
