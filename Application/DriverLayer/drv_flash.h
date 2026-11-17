/**
 ******************************************************************************
 * @file    drv_flash.h
 * @author  RobotPilots 镖架电控
 * @brief   STM32H723 内部 Flash 参数扇区驱动
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  H723VG：单 Bank 1MB，8 个 128KB 扇区；编程单位是 256 位 Flash 字(32 字节)，
 *  每个 Flash 字擦除后只能写一次。参数用最后一个扇区(扇区 7，0x080E0000)，
 *  程序区在 DM-MC02.sct 中限制为前 896KB。
 *  WARNING: 单 Bank 擦写期间 CPU 从同一 Bank 取指会停顿。按 DS13313 表 44
 *  (x32 并行，即 FLASH_VOLTAGE_RANGE_3)：擦一个扇区典型 1.1 s、最大 2.2 s；
 *  写一个 Flash 字典型 130 us、最大 260 us，一槽 8 个字约 1~2 ms。
 *  停顿期间所有任务和中断都停住，CAN 不发控制帧。
 *  只允许在 SAFE 且电机无输出时擦写，由调用方保证。
 *  NOTE: Keil 下载设置用"Erase Sectors"，不要用"Erase Full Chip"，否则参数被清。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DRV_FLASH_H
#define __DRV_FLASH_H

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported macro ------------------------------------------------------------*/
#define DRV_FLASH_PARAM_ADDR     (0x080E0000UL)   /* 扇区 7 起始地址 */
#define DRV_FLASH_PARAM_SECTOR   (FLASH_SECTOR_7) /* 参数扇区号 */
#define DRV_FLASH_PARAM_SIZE     (0x00020000UL)   /* 扇区 128KB */
#define DRV_FLASH_WORD_SIZE      (32U)            /* Flash 字字节数 */

/* Exported functions --------------------------------------------------------*/
HAL_StatusTypeDef Drv_Flash_Erase_Param(void);
HAL_StatusTypeDef Drv_Flash_Program(uint32_t addr, const uint8_t *data, uint32_t len);

#endif /* __DRV_FLASH_H */
