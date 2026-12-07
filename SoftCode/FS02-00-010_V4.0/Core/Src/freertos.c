#include "main.h"
#include "cmsis_os2.h"
#include "master_app.h"

static void LedTask(void *argument)
{
    (void)argument;
    for (;;) {
        osDelay(500U);
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}

void MX_FREERTOS_Init(void)
{
    static const osThreadAttr_t LinkTask_attributes = {
        .name = "LinkTask", .priority = osPriorityAboveNormal, .stack_size = 2048U
    };
    static const osThreadAttr_t XAxisTask_attributes = {
        .name = "XAxisTask", .priority = osPriorityNormal, .stack_size = 3072U
    };
    static const osThreadAttr_t LedTask_attributes = {
        .name = "LedTask", .priority = osPriorityLow, .stack_size = 512U
    };

    MasterApp_Init();
    if (osThreadNew(MasterApp_LinkTask, NULL, &LinkTask_attributes) == NULL ||
        osThreadNew(MasterApp_XAxisTask, NULL, &XAxisTask_attributes) == NULL ||
        osThreadNew(LedTask, NULL, &LedTask_attributes) == NULL)
        Error_Handler();
}
