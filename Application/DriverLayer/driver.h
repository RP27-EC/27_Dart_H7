/**
 ******************************************************************************
 * @file        driver.h
 * @author      RobotPilots 镖架电控
 * @brief       Drivers' Manager(妙板 DM-MC02 / STM32H723)
 * @version     V0.8
 * @date        2026-11-11
 ******************************************************************************
 * @attention
 *  C 板版本中的 drv_flash、drv_spi(IMU)与 drv_gpio(位带宏，M7 无位带)
 *  不迁移；需要时按 H7 外设重新编写。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __DRIVER_H
#define __DRIVER_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include "stdbool.h"

#include "drv_can.h"
#include "drv_tick.h"
#include "drv_tim.h"
#include "drv_uart.h"
#include "drv_pwm.h"

/* Exported functions --------------------------------------------------------*/
void DRIVER_Init(void);

#endif
