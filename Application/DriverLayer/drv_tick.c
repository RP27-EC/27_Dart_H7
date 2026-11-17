/**
 ******************************************************************************
 * @file    drv_tick.c
 * @author  RobotPilots 镖架电控
 * @brief   微秒时间戳与阻塞延时(基于 HAL 时基 TIM6)
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  系统有两套时基：FreeRTOS 用 SysTick，HAL 用 TIM6(1 MHz 计数，1 ms 溢出)。
 *  micros = HAL_GetTick()*1000 + TIM6->CNT。读 ms 与 CNT 之间若跨过 1 ms
 *  边界则重读；但若 TIM6 中断被更高优先级中断或关中断延后，CNT 已回零而
 *  ms 未加一，结果仍可能回跳最多 1 ms。
 *  约 71.6 分钟回绕一次，调用方用无符号差值计算间隔即可。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_tick.h"

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  获取当前时间
 * @param  无
 * @retval 上电以来的微秒数
 */
uint32_t micros(void)
{
    uint32_t ms;
    uint32_t us;

    do {
        ms = HAL_GetTick();
        us = TIM6->CNT;
    } while (ms != HAL_GetTick());

    return (ms * 1000U) + us;
}

/**
 * @brief  微秒级忙等延时
 * @param  us 延时时长 µs
 * @retval 无
 */
void delay_us(uint32_t us)
{
    uint32_t now = micros();

    while ((micros() - now) < us) {
    }
}

/**
 * @brief  毫秒级忙等延时
 * @param  ms 延时时长 ms
 * @retval 无
 */
void delay_ms(uint32_t ms)
{
    while (ms--) {
        delay_us(1000U);
    }
}
