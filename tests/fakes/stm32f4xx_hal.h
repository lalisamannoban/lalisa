#ifndef TEST_STM32F4XX_HAL_H
#define TEST_STM32F4XX_HAL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct {
    bool blocked;
    bool hold;
    uint32_t pending;
    unsigned aborts;
} CAN_HandleTypeDef;

typedef struct {
    uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId, ExtId, IDE, RTR, DLC, Timestamp, FilterMatchIndex;
} CAN_RxHeaderTypeDef;

#define CAN_ID_STD 0U
#define CAN_ID_EXT 4U
#define CAN_RTR_DATA 0U
#define CAN_RTR_REMOTE 2U
#define CAN_TX_MAILBOX0 1U
#define CAN_TX_MAILBOX1 2U
#define CAN_TX_MAILBOX2 4U

typedef struct { volatile uint32_t BKP17R, BKP18R, BKP19R; } RTC_TypeDef;
typedef struct UART_HandleTypeDef UART_HandleTypeDef;
typedef struct GPIO_TypeDef GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
typedef struct { uint32_t BDCR; } RCC_TypeDef;
typedef struct { uint32_t OscillatorType, LSIState; } RCC_OscInitTypeDef;

extern RTC_TypeDef test_rtc;
extern RCC_TypeDef test_rcc;
extern bool test_pwr_clock;
#define RTC (&test_rtc)
#define RCC (&test_rcc)
#define RCC_RTCCLKSOURCE_LSI 0x0200U
#define RCC_OSCILLATORTYPE_LSI 0x08U
#define RCC_LSI_ON 1U
#define __HAL_RCC_PWR_CLK_ENABLE() (test_pwr_clock = true)
#define __HAL_RCC_GET_RTC_SOURCE() (RCC->BDCR & 0x0300U)
#define __HAL_RCC_RTC_CONFIG(source) (RCC->BDCR |= (source))
#define __HAL_RCC_RTC_ENABLE() (RCC->BDCR |= 0x8000U)

void HAL_PWR_EnableBkUpAccess(void);
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *oscillator);
uint32_t HAL_GetTick(void);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *can);
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *can, uint32_t mailboxes);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, CAN_TxHeaderTypeDef *header,
                                      uint8_t data[], uint32_t *mailbox);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *can, uint32_t mailboxes);
uint32_t TestHal_GetPrimask(void);
void TestHal_DisableIrq(void);
void TestHal_SetPrimask(uint32_t value);
#define __get_PRIMASK() TestHal_GetPrimask()
#define __disable_irq() TestHal_DisableIrq()
#define __set_PRIMASK(value) TestHal_SetPrimask(value)

#endif
