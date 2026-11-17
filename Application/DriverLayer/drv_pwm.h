/**
 ******************************************************************************
 * @file    drv_pwm.h
 * @author  RobotPilots 镖架电控
 * @brief   妙板四路舵机 PWM 驱动接口(TIM1 + TIM2)
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  1. 通道与引脚(妙板)：
 *     CH1 TIM1_CH1 PE9  撒放器
 *     CH2 TIM1_CH3 PE13 剪叉A
 *     CH3 TIM2_CH1 PA0  剪叉B
 *     CH4 TIM2_CH3 PA2  储弹限位
 *  2. 两个定时器都是 1 MHz 计数、ARR=19999，周期 20 ms(50 Hz)。PSC 在
 *     PWM_Servo_Init 中按实际定时器时钟重算，不依赖 tim.c 里的初值。
 *  3. 剪叉 A/B 分属 TIM1/TIM2，频率相同但相位不同步；舵机按脉宽定位，
 *     相位差不影响位置，两侧是否同步动作需实机观察。
 *  4. 只负责写比较值，脉宽合法范围由 servo 设备层限制。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DRV_PWM_H
#define __DRV_PWM_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  舵机 PWM 通道编号
 */
typedef enum {
    PWM_SERVO_CH1 = 0,   /* TIM1_CH1 PE9  撒放器 */
    PWM_SERVO_CH2,       /* TIM1_CH3 PE13 剪叉A */
    PWM_SERVO_CH3,       /* TIM2_CH1 PA0  剪叉B */
    PWM_SERVO_CH4,       /* TIM2_CH3 PA2  储弹限位 */
    PWM_SERVO_CH_NUM,    /* 通道总数 */
} pwm_servo_ch_e;

/* Exported functions --------------------------------------------------------*/
void PWM_Servo_Init(void);
void PWM_Servo_Set_Pulse(pwm_servo_ch_e ch, uint16_t pulse_us);
uint32_t DRV_Tim_Get_Clock(const TIM_TypeDef *instance);

#endif /* __DRV_PWM_H */
