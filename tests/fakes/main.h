#ifndef TEST_MAIN_H
#define TEST_MAIN_H

#include "stm32f4xx_hal.h"

extern GPIO_TypeDef test_gpio;
#define SW1_GPIO_Port (&test_gpio)
#define SW1_Pin (1U << 5)

#endif
