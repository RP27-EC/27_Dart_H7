/**
 ******************************************************************************
 * @file    drv_flash.c
 * @author  RobotPilots 镖架电控
 * @brief   STM32H723 内部 Flash 参数扇区驱动实现
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  只操作扇区 7；地址越界或未按 32 字节对齐时直接返回 HAL_ERROR。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_flash.h"
#include <string.h>

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  擦除参数扇区(阻塞，CPU 会停顿)
 */
HAL_StatusTypeDef Drv_Flash_Erase_Param(void)
{
    FLASH_EraseInitTypeDef erase;
    uint32_t sector_err = 0U;
    HAL_StatusTypeDef st;

    memset(&erase, 0, sizeof(erase));
    erase.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase.Banks = FLASH_BANK_1;
    erase.Sector = DRV_FLASH_PARAM_SECTOR;
    erase.NbSectors = 1U;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;

    st = HAL_FLASH_Unlock();
    if (st == HAL_OK) {
        st = HAL_FLASHEx_Erase(&erase, &sector_err);
    }
    (void)HAL_FLASH_Lock();
    return st;
}

/**
 * @brief  按 Flash 字写入参数扇区
 * @param  addr 目标地址，32 字节对齐，位于参数扇区内
 * @param  data 源数据(任意对齐，内部拷贝到对齐缓冲)
 * @param  len  字节数，32 的整数倍
 */
HAL_StatusTypeDef Drv_Flash_Program(uint32_t addr, const uint8_t *data, uint32_t len)
{
    static uint32_t s_word[DRV_FLASH_WORD_SIZE / 4U];   /* 对齐源缓冲 */
    HAL_StatusTypeDef st;
    uint32_t off;

    if (((addr % DRV_FLASH_WORD_SIZE) != 0U) || ((len % DRV_FLASH_WORD_SIZE) != 0U) ||
        (addr < DRV_FLASH_PARAM_ADDR) ||
        ((addr + len) > (DRV_FLASH_PARAM_ADDR + DRV_FLASH_PARAM_SIZE))) {
        return HAL_ERROR;
    }
    st = HAL_FLASH_Unlock();
    for (off = 0U; (st == HAL_OK) && (off < len); off += DRV_FLASH_WORD_SIZE) {
        memcpy(s_word, data + off, DRV_FLASH_WORD_SIZE);
        st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, addr + off, (uint32_t)s_word);
    }
    (void)HAL_FLASH_Lock();
    return st;
}
