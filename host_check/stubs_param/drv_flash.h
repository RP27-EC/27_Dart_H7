/* host_check 桩：参数扇区换成内存数组 */
#ifndef __DRV_FLASH_STUB_H
#define __DRV_FLASH_STUB_H
#include "stm32h7xx_hal.h"
typedef enum { HAL_OK = 0, HAL_ERROR } HAL_StatusTypeDef;
#define DRV_FLASH_PARAM_SIZE  (0x1000UL)
extern uint8_t g_flash[DRV_FLASH_PARAM_SIZE];
#define DRV_FLASH_PARAM_ADDR  ((uintptr_t)g_flash)
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef Drv_Flash_Erase_Param(void);
HAL_StatusTypeDef Drv_Flash_Program(uint32_t addr, const uint8_t *data, uint32_t len);
#endif
