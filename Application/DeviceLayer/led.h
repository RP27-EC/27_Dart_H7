/**
 ******************************************************************************
 * @file    led.h
 * @author  RobotPilots 镖架电控
 * @brief   状态指示灯(妙板板载单颗 WS2812)
 * @version V1.0
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  1. V1.0 精简为心跳灯：正常绿色 1 Hz 闪，有故障红色 1 Hz 闪，
 *     只用来判断主控是否在运行；储能、找零等状态看串口屏。
 *  2. Led_Set 只记录颜色和亮灭，Led_Flush 由 LedTask 每周期调用一次，
 *     重发当前颜色。即使某帧受干扰，下一周期也会纠正。
 *  3. WARNING: WS2812 会锁存最后一次收到的颜色。固件卡死时灯会停在
 *     卡死前的颜色，停止闪烁才说明卡死；闪烁也不能当作安全的证明。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef _LED_H
#define _LED_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  指示灯颜色
 */
typedef enum {
    LED_COLOR_OFF = 0,   /* 熄灭 */
    LED_COLOR_RED,       /* 红：有故障 */
    LED_COLOR_GREEN,     /* 绿：无故障 */
    LED_COLOR_NUM,       /* 颜色数 */
} led_color_e;

/* Exported functions --------------------------------------------------------*/
void Led_Init(void);
void Led_Set(led_color_e color, bool on);
void Led_Flush(void);

#endif /* _LED_H */
