/**
 ******************************************************************************
 * @file    drv_ws2812.h
 * @author  RobotPilots 镖架电控
 * @brief   妙板板载 WS2812 驱动(SPI6 MOSI PA7 模拟单线时序)
 * @version V0.9
 * @date    2026-11-12
 ******************************************************************************
 * @attention
 *  1. 妙板只有 1 颗板载 WS2812，数据线接 SPI6_MOSI(PA7)；SCK(PA5)不使用。
 *  2. 时序：SPI6 内核时钟改为 HSE 24 MHz，4 分频得 6 MHz，1 个 SPI 位约
 *     167 ns。WS2812 的 1 位用 1 个 SPI 字节表示：
 *       0 码 0x60 -> 高 333 ns / 低 1000 ns
 *       1 码 0x78 -> 高 667 ns / 低 667 ns
 *     一帧 24 位 GRB + 1 个 0x00 尾字节，约 33 µs。
 *  3. SPI6 在 D3 域，DMA1/DMA2 不能直接访问，这里用阻塞发送，
 *     只能在任务中调用(LedTask)，不得在中断中调用。
 *  4. MX_SPI6_Init 中开启 MasterKeepIOState，SPI 关闭后 MOSI 保持低电平，
 *     保证帧间锁存所需的低电平时间。
 *  NOTE: 时序按 WS2812B 手册的典型窗口推算，未用示波器实测。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DRV_WS2812_H
#define __DRV_WS2812_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 发送统计(只增不减，供 MemRW3/Ozone 观察)
 */
typedef struct {
    uint32_t tx_ok;        /* 发送成功帧数 */
    uint32_t tx_fail;      /* 发送失败帧数 */
} drv_ws2812_stat_t;

/* Exported variables --------------------------------------------------------*/
extern volatile drv_ws2812_stat_t g_ws2812_stat;

/* Exported functions --------------------------------------------------------*/
HAL_StatusTypeDef WS2812_Write(uint8_t red, uint8_t green, uint8_t blue);

#endif /* __DRV_WS2812_H */
