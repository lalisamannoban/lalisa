/*
 * 22 颗 WS2812B-2020-V6。PA6 = TIM3 通道 1。
 * 颜色数组用红、绿、蓝。编码时改成绿、红、蓝，高位先发。
 * 0 的比较值是 26，1 的比较值是 52，位周期 1.25 us（ARR=104，84 MHz）。
 * 帧尾 256 个 0 用来锁存。DMA1 Stream2 通道 5 在更新事件写入 CCR1。
 * 发送过程中不改 s_frame。颜色没变不启动 DMA。
 */
#include "ws2812.h"
#include "tim.h"
#include "stm32f4xx_hal.h"

#define WS2812_BITS_PER_LED 24u
#define WS2812_RESET_SLOTS  256u
#define WS2812_FRAME_SLOTS  ((WS2812_LED_COUNT * WS2812_BITS_PER_LED) + WS2812_RESET_SLOTS)
#define WS2812_CCR_0        26u
#define WS2812_CCR_1        52u
#define WS2812_WAIT_MS      10u

static DMA_HandleTypeDef s_hdma;
static volatile uint8_t s_busy;
static uint8_t s_dirty;
static uint8_t s_color[WS2812_LED_COUNT][3];
static uint16_t s_frame[WS2812_FRAME_SLOTS];

/** 高位先发。0 用比较值 26，1 用比较值 52。不要改这两个数来调亮度。 */
static void encode_byte(uint16_t **cursor, uint8_t value)
{
    uint8_t mask;

    for (mask = 0x80u; mask != 0u; mask >>= 1) {
        *(*cursor)++ = ((value & mask) != 0u) ? WS2812_CCR_1 : WS2812_CCR_0;
    }
}

/** 22 颗灯按绿、红、蓝编码，再补 256 个比较值 0 作为复位锁存。 */
static void encode_frame(void)
{
    uint16_t *cursor = s_frame;
    uint8_t led;
    uint16_t i;

    for (led = 0u; led < WS2812_LED_COUNT; led++) {
        encode_byte(&cursor, s_color[led][1]);
        encode_byte(&cursor, s_color[led][0]);
        encode_byte(&cursor, s_color[led][2]);
    }
    for (i = 0u; i < WS2812_RESET_SLOTS; i++) {
        *cursor++ = 0u;
    }
}

/*
 * 传输结束。关掉更新 DMA，比较值写 0，再停定时器。
 * 复位段有 256 个低电平，即使丢掉末尾一个时隙也仍超过 280 us。
 */
static void finish_transfer(void)
{
    __HAL_TIM_DISABLE_DMA(&htim3, TIM_DMA_UPDATE);
    TIM3->CCR1 = 0u;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR &= ~TIM_SR_UIF;
    __HAL_TIM_DISABLE(&htim3);
    s_busy = 0u;
}

static void dma_done(DMA_HandleTypeDef *hdma)
{
    (void)hdma;
    finish_transfer();
}

/*
 * 先把比较预装关掉，把第 0 个时隙写进当前比较值；
 * 再打开预装，把第 1 个时隙写进影子寄存器。
 * DMA 从第 2 个时隙开始，避免第 0 位被预装重复发出。
 */
static void arm_timer(void)
{
    __HAL_TIM_DISABLE(&htim3);
    __HAL_TIM_DISABLE_DMA(&htim3, TIM_DMA_UPDATE);
    TIM3->CNT = 0u;
    TIM3->CCMR1 &= ~TIM_CCMR1_OC1PE;
    TIM3->CCR1 = s_frame[0];
    TIM3->CCMR1 |= TIM_CCMR1_OC1PE;
    TIM3->CCR1 = s_frame[1];
    TIM3->SR &= ~TIM_SR_UIF;
}

/*
 * PA6 复用 TIM3 通道 1，速度必须是高速。
 * 定时器 84 MHz，预分频 0，自动重装 104，一位 1.25 us。
 * 初始化后关掉计数器并把比较值写成 0，数据线空闲为低。
 */
void Ws2812_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);

    __HAL_RCC_DMA1_CLK_ENABLE();
    s_hdma.Instance = DMA1_Stream2;
    s_hdma.Init.Channel = DMA_CHANNEL_5;
    s_hdma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    s_hdma.Init.PeriphInc = DMA_PINC_DISABLE;
    s_hdma.Init.MemInc = DMA_MINC_ENABLE;
    s_hdma.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_hdma.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    s_hdma.Init.Mode = DMA_NORMAL;
    s_hdma.Init.Priority = DMA_PRIORITY_HIGH;
    s_hdma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    s_hdma.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    s_hdma.Init.MemBurst = DMA_MBURST_SINGLE;
    s_hdma.Init.PeriphBurst = DMA_PBURST_SINGLE;
    (void)HAL_DMA_Init(&s_hdma);
    s_hdma.XferCpltCallback = dma_done;
    s_hdma.XferErrorCallback = dma_done;
    __HAL_LINKDMA(&htim3, hdma[TIM_DMA_ID_UPDATE], s_hdma);

    HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);

    htim3.Init.Prescaler = 0u;
    htim3.Init.Period = 104u;
    TIM3->PSC = 0u;
    TIM3->ARR = 104u;
    (void)HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    __HAL_TIM_DISABLE(&htim3);
    TIM3->CCR1 = 0u;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->SR &= ~TIM_SR_UIF;
    s_busy = 0u;
    s_dirty = 0u;
}

/** 改全部灯的红绿蓝。颜色没变不置脏位。调用后还要 Show 才会发出。 */
void Ws2812_SetAll(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t i;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (i = 0u; i < WS2812_LED_COUNT; i++) {
        if ((s_color[i][0] != r) || (s_color[i][1] != g) || (s_color[i][2] != b)) {
            s_color[i][0] = r;
            s_color[i][1] = g;
            s_color[i][2] = b;
            s_dirty = 1u;
        }
    }
    if (primask == 0u) {
        __enable_irq();
    }
}

/** 改一颗灯。序号从 0 起，0 是直接接 PA6 的那一颗。越界返回 false。 */
bool Ws2812_SetPixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b)
{
    uint32_t primask;

    if (index >= WS2812_LED_COUNT) {
        return false;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if ((s_color[index][0] != r) || (s_color[index][1] != g) || (s_color[index][2] != b)) {
        s_color[index][0] = r;
        s_color[index][1] = g;
        s_color[index][2] = b;
        s_dirty = 1u;
    }
    if (primask == 0u) {
        __enable_irq();
    }
    return true;
}

/*
 * 上一帧还在发就返回 false，并且不改 s_frame。
 * 没有新颜色返回 true。DMA 启动失败也返回 false，并把脏位设回，方便再试。
 */
bool Ws2812_Show(void)
{
    uint32_t primask = __get_PRIMASK();
    HAL_StatusTypeDef dma;

    __disable_irq();
    if (s_busy != 0u) {
        if (primask == 0u) {
            __enable_irq();
        }
        return false;
    }
    if (s_dirty == 0u) {
        if (primask == 0u) {
            __enable_irq();
        }
        return true;
    }
    encode_frame();
    s_dirty = 0u;
    s_busy = 1u;
    if (primask == 0u) {
        __enable_irq();
    }

    arm_timer();
    dma = HAL_DMA_Start_IT(&s_hdma,
                           (uint32_t)&s_frame[2],
                           (uint32_t)&TIM3->CCR1,
                           WS2812_FRAME_SLOTS - 2u);
    if (dma != HAL_OK) {
        TIM3->CCMR1 |= TIM_CCMR1_OC1PE;
        TIM3->CCR1 = 0u;
        TIM3->EGR = TIM_EGR_UG;
        TIM3->SR &= ~TIM_SR_UIF;
        s_dirty = 1u;
        s_busy = 0u;
        return false;
    }
    __HAL_TIM_ENABLE_DMA(&htim3, TIM_DMA_UPDATE);
    __HAL_TIM_ENABLE(&htim3);
    return true;
}

/** 只给调度器启动前的上电帧用。超过 10 ms 就强制收尾，避免卡死在进系统之前。 */
void Ws2812_WaitIdle(void)
{
    uint32_t start = HAL_GetTick();

    while (s_busy != 0u) {
        if ((HAL_GetTick() - start) >= WS2812_WAIT_MS) {
            finish_transfer();
            break;
        }
    }
}

/** DMA1 Stream2 中断转入。完成和错误都走 finish_transfer，回调里不调用 FreeRTOS。 */
void Ws2812_OnDmaIrq(void)
{
    HAL_DMA_IRQHandler(&s_hdma);
}
