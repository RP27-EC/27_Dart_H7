/**
 ******************************************************************************
 * @file    led_rule.h
 * @author  RobotPilots 镖架电控
 * @brief   单颗 RGB 指示灯的灯语选择(纯函数，可上位机检查)
 * @version V0.9
 * @date    2026-11-12
 ******************************************************************************
 * @attention
 *  妙板只有 1 颗灯，按优先级只显示一种状态(数字越小越优先)：
 *    1 已储能或待发      红色快闪 4 Hz
 *    2 有故障            红色常亮
 *    3 流程中止 ABORTED  红色慢闪 1 Hz
 *    4 有轴在找零        绿色快闪 4 Hz
 *    5 储能状态未确认    黄色慢闪 1 Hz
 *    6 遥控与电机全在线  绿色常亮
 *    7 仅遥控在线        蓝色常亮
 *    8 其他(遥控离线)    蓝色慢闪 1 Hz
 *  NOTE: 与 C 板不同，"已储能"排在"故障"之前：单灯只能显示一种状态时，
 *        优先提示人员远离射线方向；故障另有蜂鸣器 3 声提示。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __LED_RULE_H
#define __LED_RULE_H

/* Includes ------------------------------------------------------------------*/
#include "led.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  灯语输入
 */
typedef struct {
    bool stored;          /* 已储能或待发 */
    bool fault;           /* 故障位图非 0 */
    bool aborted;         /* 流程中止 */
    bool zeroing;         /* 有轴在找零 */
    bool energy_unknown;  /* 储能状态未确认 */
    bool rc_online;       /* 遥控在线 */
    bool motors_online;   /* 四台电机全在线 */
} led_rule_in_t;

/**
 * @brief  灯语输出
 */
typedef struct {
    led_color_e color;    /* 颜色 */
    bool        on;       /* 本周期亮或灭 */
} led_rule_out_t;

/* Exported functions --------------------------------------------------------*/
led_rule_out_t Led_Rule_Select(const led_rule_in_t *in, uint32_t now_ms);

#endif /* __LED_RULE_H */
