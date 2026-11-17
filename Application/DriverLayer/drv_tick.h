/**
 ******************************************************************************
 * @file    drv_tick.h
 * @author  RobotPilots 镖架电控
 * @brief   微秒时间戳与阻塞延时(基于 HAL 时基 TIM6)
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  妙板 HAL 时基由 TIM2 改为 TIM6(TIM2 给舵机 PWM)，TIM6 1 MHz 计数、
 *  1 ms 溢出。delay_us / delay_ms 为忙等，不引起任务调度。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __TICK_DRV_H
#define __TICK_DRV_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported functions --------------------------------------------------------*/
uint32_t micros(void);
void delay_us(uint32_t us);
void delay_ms(uint32_t ms);

#endif /* __TICK_DRV_H */
