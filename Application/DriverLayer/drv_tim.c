/**
 ******************************************************************************
 * @file    drv_tim.c
 * @author  RobotPilots 镖架电控
 * @brief   定时器驱动：板载蜂鸣器(TIM12_CH2 PB15)
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  上电时比较值为 0(静音)。buzzer_on 先写 PSC 再写比较值，PSC 在下一个
 *  更新事件生效，首个周期可能沿用旧频率，对提示音无影响。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_tim.h"

/* Private variables ---------------------------------------------------------*/
extern TIM_HandleTypeDef htim12;

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  启动蜂鸣器 PWM 通道(静音)
 * @param  无
 * @retval 无
 */
void BUZZER_TIM_Init(void)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
    (void)HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);
}

/**
 * @brief  蜂鸣器发声
 * @param  psc 预分频值，决定音调
 * @param  pwm 比较值，决定占空比(ARR=1999)
 * @retval 无
 */
void buzzer_on(uint16_t psc, uint16_t pwm)
{
    __HAL_TIM_SET_PRESCALER(&htim12, psc);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, pwm);
}

/**
 * @brief  蜂鸣器静音
 * @param  无
 * @retval 无
 */
void buzzer_off(void)
{
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
}
