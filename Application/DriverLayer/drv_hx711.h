/**
 ******************************************************************************
 * @file    drv_hx711.h
 * @author  RobotPilots 镖架电控
 * @brief   HX711 两线时序驱动(GPIO 软件时序，A 通道增益 128)
 * @version V0.1
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  1. HX711 不是 I2C/SPI：DOUT 变低表示一次转换完成，随后 MCU 在 SCK 上
 *     打 24 个脉冲逐位读出补码(高位在前)，第 25 个脉冲选择下次为
 *     A 通道、增益 128。
 *  2. WARNING: SCK 高电平持续超过 60 us 会让 HX711 进入掉电，读数错乱。
 *     只在每个 SCK 高电平期间关中断(约 1.5 us)，保证高电平不被拉长。
 *  3. 微秒延时使用 SysTick，须先调 HX711_DelayInit，并在调度器启动后读取。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DRV_HX711_H
#define __DRV_HX711_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported macro ------------------------------------------------------------*/
#define HX711_RAW_MAX     (0x7FFFFF)    /* 正向饱和码 */
#define HX711_RAW_MIN     (-0x800000)   /* 负向饱和码 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief 一路 HX711 的引脚
 */
typedef struct {
    GPIO_TypeDef *sck_port;   /* SCK 端口，推挽输出 */
    uint16_t      sck_pin;    /* SCK 引脚掩码 */
    GPIO_TypeDef *dt_port;    /* DOUT 端口，上拉输入 */
    uint16_t      dt_pin;     /* DOUT 引脚掩码 */
} hx711_hw_t;

/* Exported functions --------------------------------------------------------*/
void    HX711_DelayInit(void);
void    HX711_Init(const hx711_hw_t *hw);
uint8_t HX711_IsReady(const hx711_hw_t *hw);
int32_t HX711_Read(const hx711_hw_t *hw);

#endif /* __DRV_HX711_H */
