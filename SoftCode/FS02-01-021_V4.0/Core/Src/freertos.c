#include "main.h"
#include "cmsis_os2.h"
#include "slave_app.h"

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
    static const osThreadAttr_t YAxisTask_attributes = {
        .name = "YAxisTask", .priority = osPriorityNormal, .stack_size = 3072U
    };
    static const osThreadAttr_t ZAxisTask_attributes = {
        .name = "ZAxisTask", .priority = osPriorityNormal, .stack_size = 3072U
    };
    static const osThreadAttr_t GripperTask_attributes = {
        .name = "GripperTask", .priority = osPriorityNormal, .stack_size = 3072U
    };
    static const osThreadAttr_t LedTask_attributes = {
        .name = "LedTask", .priority = osPriorityLow, .stack_size = 512U
    };

    SlaveApp_Init();
    if (osThreadNew(SlaveApp_LinkTask, NULL, &LinkTask_attributes) == NULL ||
        osThreadNew(SlaveApp_YAxisTask, NULL, &YAxisTask_attributes) == NULL ||
        osThreadNew(SlaveApp_ZAxisTask, NULL, &ZAxisTask_attributes) == NULL ||
        osThreadNew(SlaveApp_GripperTask, NULL, &GripperTask_attributes) == NULL ||
        osThreadNew(LedTask, NULL, &LedTask_attributes) == NULL)
        Error_Handler();
}
