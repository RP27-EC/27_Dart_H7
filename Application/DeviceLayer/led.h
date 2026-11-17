/**
 ******************************************************************************
 * @file    led.h
 * @author  RobotPilots 镖架电控
 * @brief   状态指示灯(妙板板载单颗 WS2812)
 * @version V0.9
 * @date    2026-11-12
 ******************************************************************************
 * @attention
 *  1. 妙板只有 1 颗 RGB 灯，不能像 C 板那样蓝/绿/红三灯同时各表示一件事，
 *     灯语改为"按优先级只显示最重要的一种状态"，见 dart_app.c 与遥控器手册。
 *  2. Led_Set 只记录颜色和亮灭，Led_Flush 由 LedTask 每周期调用一次，
 *     重发当前颜色。即使某帧受干扰，下一周期也会纠正。
 *  3. WARNING: WS2812 会锁存最后一次收到的颜色。固件卡死时灯会停在
 *     卡死前的颜色(可能是常亮绿色)，不能把"灯是绿色"当作安全的证明。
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
    LED_COLOR_RED,       /* 红：储能/故障/中止 */
    LED_COLOR_GREEN,     /* 绿：正常/找零 */
    LED_COLOR_BLUE,      /* 蓝：等待电机 */
    LED_COLOR_YELLOW,    /* 黄：储能未确认 */
    LED_COLOR_NUM,       /* 颜色数 */
} led_color_e;

/* Exported functions --------------------------------------------------------*/
void Led_Init(void);
void Led_Set(led_color_e color, bool on);
void Led_Flush(void);

#endif /* _LED_H */
