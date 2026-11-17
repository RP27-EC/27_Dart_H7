/**
 ******************************************************************************
 * @file    led_rule.c
 * @author  RobotPilots 镖架电控
 * @brief   单颗 RGB 指示灯的灯语选择(纯函数)
 * @version V0.9
 * @date    2026-11-12
 ******************************************************************************
 * @attention
 *  优先级表见 led_rule.h。闪烁相位直接由 now_ms 计算，与 C 板一致：
 *  快闪 125 ms 亮 / 125 ms 灭，慢闪 500 ms 亮 / 500 ms 灭。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "led_rule.h"

/* Private macro -------------------------------------------------------------*/
#define LED_BLINK_FAST_MS    (125U)   /* 快闪半周期 ms */
#define LED_BLINK_SLOW_MS    (500U)   /* 慢闪半周期 ms */

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  按优先级选择指示灯颜色与亮灭
 * @param  in     当前状态
 * @param  now_ms 当前时刻 ms
 * @retval 颜色与亮灭；in 为 NULL 时返回红色常亮
 */
led_rule_out_t Led_Rule_Select(const led_rule_in_t *in, uint32_t now_ms)
{
    led_rule_out_t out;
    bool blink_fast = ((now_ms / LED_BLINK_FAST_MS) % 2U) == 0U;
    bool blink_slow = ((now_ms / LED_BLINK_SLOW_MS) % 2U) == 0U;

    if (in == NULL) {
        out.color = LED_COLOR_RED;
        out.on = true;
    } else if (in->stored) {
        out.color = LED_COLOR_RED;
        out.on = blink_fast;
    } else if (in->fault) {
        out.color = LED_COLOR_RED;
        out.on = true;
    } else if (in->aborted) {
        out.color = LED_COLOR_RED;
        out.on = blink_slow;
    } else if (in->zeroing) {
        out.color = LED_COLOR_GREEN;
        out.on = blink_fast;
    } else if (in->energy_unknown) {
        out.color = LED_COLOR_YELLOW;
        out.on = blink_slow;
    } else if (in->rc_online && in->motors_online) {
        out.color = LED_COLOR_GREEN;
        out.on = true;
    } else if (in->rc_online) {
        out.color = LED_COLOR_BLUE;
        out.on = true;
    } else {
        out.color = LED_COLOR_BLUE;
        out.on = blink_slow;
    }
    return out;
}
