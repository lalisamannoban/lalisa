#ifndef WS2812_H
#define WS2812_H

#include <stdint.h>
#include <stdbool.h>

/**
 * 22 颗 WS2812B-2020-V6，数据脚 PA6 / TIM3 通道 1。
 * 颜色按红、绿、蓝保存。线上顺序由编码换成绿、红、蓝。
 * 灯序号从 0 起，0 是直接接 PA6 的那一颗。
 *
 * 上电蓝色只改下面三个数。运行中改色调用 SetAll 或 SetPixel，再调用 Show。
 * Show 在上一帧还没发完时返回 false，不改正在发送的波形。
 */

#define WS2812_LED_COUNT 22u

#define WS2812_BOOT_R 10u
#define WS2812_BOOT_G 10u
#define WS2812_BOOT_B 10u


void Ws2812_Init(void);
void Ws2812_SetAll(uint8_t r, uint8_t g, uint8_t b);
bool Ws2812_SetPixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b);

/** 有新颜色且 DMA 空闲时启动一帧。已启动或没有新颜色返回 true，正忙返回 false。 */
bool Ws2812_Show(void);

/** 查询等待当前帧结束。只在调度器启动前的上电发送里使用。 */
void Ws2812_WaitIdle(void);

void Ws2812_OnDmaIrq(void);

#endif
