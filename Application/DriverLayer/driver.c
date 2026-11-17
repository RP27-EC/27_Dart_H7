/**
 ******************************************************************************
 * @file        driver.c
 * @author      RobotPilots 镖架电控
 * @brief       Drivers' Manager(妙板 DM-MC02 / STM32H723)
 * @version     V0.8
 * @date        2026-11-11
 ******************************************************************************
 * @attention
 *  调用顺序：main.c 中 MX_xxx_Init -> Dart_Motor_Init -> DRIVER_Init。
 *  CAN 放最后启动，保证电机组结构体已初始化后才开始接收反馈。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "driver.h"

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  启动各驱动(串口接收、舵机 PWM、蜂鸣器、FDCAN)
 * @param  无
 * @retval 无
 */
void DRIVER_Init(void)
{
	DRV_UART_Init();	/* UART5/USART1/UART8/USART10 空闲接收 */
	PWM_Servo_Init();	/* TIM1/TIM2 四路舵机 */
	BUZZER_TIM_Init();	/* TIM12_CH2 蜂鸣器 */
	CAN_Filter_Init();	/* FDCAN1/FDCAN2 */
}
