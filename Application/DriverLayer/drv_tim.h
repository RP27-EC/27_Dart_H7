/**
 ******************************************************************************
 * @file    drv_tim.h
 * @author  RobotPilots 镖架电控
 * @brief   定时器驱动：板载蜂鸣器(TIM12_CH2 PB15)
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  妙板蜂鸣器接 TIM12_CH2(PB15)，TIM12 在 APB1，ARR=1999。
 *  频率 = 定时器时钟 / (psc+1) / 2000；占空比 = pwm / 2000。
 *  psc、pwm 由 dart_config.h 的 BUZZER_PSC / BUZZER_PWM 给出。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DRV_TIM_H
#define __DRV_TIM_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported functions --------------------------------------------------------*/
void BUZZER_TIM_Init(void);
void buzzer_on(uint16_t psc, uint16_t pwm);
void buzzer_off(void);

#endif /* __DRV_TIM_H */
