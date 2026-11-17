/**
 ******************************************************************************
 * @file    dart_param.c
 * @author  RobotPilots 镖架电控
 * @brief   Flash 参数保存实现
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  载荷结构变化时必须递增 DART_PARAM_VERSION，旧记录随即失效(用默认值)。
 *  掉电发生在写一半时，该槽 CRC 不对被跳过，读到的是上一条有效记录。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "dart_param.h"
#include "param_record.h"
#include "drv_flash.h"
#include "loadcell.h"
#include "tension.h"
#include "tf_log.h"
#include <string.h>

/* Private macro -------------------------------------------------------------*/
#define DART_PARAM_SLOT_NUM   (DRV_FLASH_PARAM_SIZE / PARAM_SLOT_SIZE)  /* 512 槽 */

/* Private types -------------------------------------------------------------*/
/**
 * @brief  保存的载荷
 */
typedef struct {
    loadcell_param_t lc;     /* 测力标定与反馈来源 */
    force_cfg_t      force;  /* 力闭环配置 */
} dart_param_payload_t;

/* 载荷超过槽容量时编译报错(数组长度为负) */
typedef char dart_param_size_check[(sizeof(dart_param_payload_t) <= PARAM_PAYLOAD_MAX) ? 1 : -1];

/* Exported variables --------------------------------------------------------*/
volatile dart_param_cmd_t g_dart_param;   /* 调试器控制块 */

/* Private variables ---------------------------------------------------------*/
static uint8_t s_slot_buf[PARAM_SLOT_SIZE] __attribute__((aligned(32)));  /* 组装缓冲 */

/* Private functions ---------------------------------------------------------*/
static const uint8_t *Dart_Param_Base(void)
{
    return (const uint8_t *)DRV_FLASH_PARAM_ADDR;
}

/**
 * @brief  执行一次保存
 * @retval dart_param_res_e
 */
static uint8_t Dart_Param_Save(void)
{
    dart_param_payload_t payload;
    param_scan_t scan;
    uint32_t addr;
    const uint8_t *flash_slot;

    memset(&payload, 0, sizeof(payload));
    Loadcell_Get_Param(&payload.lc);
    Tension_Get_Force_Cfg(&payload.force);

    Param_Scan(Dart_Param_Base(), DART_PARAM_SLOT_NUM, (uint16_t)DART_PARAM_VERSION,
               (uint16_t)sizeof(payload), &scan);
    if (scan.next_free < 0) {
        if (Drv_Flash_Erase_Param() != HAL_OK) {
            return (uint8_t)DART_PARAM_RES_ERASE_FAIL;
        }
        g_dart_param.erase_cnt++;
        scan.next_free = 0;
    }
    Param_Slot_Seal(s_slot_buf, (uint16_t)DART_PARAM_VERSION, scan.last_seq + 1U,
                    &payload, (uint16_t)sizeof(payload));
    addr = DRV_FLASH_PARAM_ADDR + ((uint32_t)scan.next_free * PARAM_SLOT_SIZE);
    if (Drv_Flash_Program(addr, s_slot_buf, PARAM_SLOT_SIZE) != HAL_OK) {
        return (uint8_t)DART_PARAM_RES_PROG_FAIL;
    }
    flash_slot = (const uint8_t *)addr;
    if ((memcmp(flash_slot, s_slot_buf, PARAM_SLOT_SIZE) != 0) ||
        !Param_Slot_Check(flash_slot, (uint16_t)DART_PARAM_VERSION, (uint16_t)sizeof(payload))) {
        return (uint8_t)DART_PARAM_RES_VERIFY_FAIL;
    }
    g_dart_param.seq = scan.last_seq + 1U;
    g_dart_param.slot = scan.next_free;
    g_dart_param.bad_slots = scan.bad_slots;
    return (uint8_t)DART_PARAM_RES_OK;
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  上电载入(在 Loadcell_Init、Tension_Init 之后，调度器启动前)
 */
void Dart_Param_Init(void)
{
#if DART_PARAM_STORE_ENABLE
    param_scan_t scan;
    dart_param_payload_t payload;

    g_dart_param.slot = -1;
    Param_Scan(Dart_Param_Base(), DART_PARAM_SLOT_NUM, (uint16_t)DART_PARAM_VERSION,
               (uint16_t)sizeof(payload), &scan);
    g_dart_param.bad_slots = scan.bad_slots;
    if (scan.last_valid < 0) {
        g_dart_param.load_result = (scan.next_free == 0) ? (uint8_t)DART_PARAM_RES_EMPTY :
                                                           (uint8_t)DART_PARAM_RES_NO_VALID;
        return;
    }
    memcpy(&payload, Dart_Param_Base() + ((uint32_t)scan.last_valid * PARAM_SLOT_SIZE) + PARAM_HEAD_SIZE,
           sizeof(payload));
    Loadcell_Apply_Param(&payload.lc);
    Tension_Apply_Force_Cfg(&payload.force);
    g_dart_param.seq = scan.last_seq;
    g_dart_param.slot = scan.last_valid;
    g_dart_param.load_result = (uint8_t)DART_PARAM_RES_OK;
#else
    g_dart_param.slot = -1;
    g_dart_param.load_result = (uint8_t)DART_PARAM_RES_DISABLED;
#endif
}

/**
 * @brief  处理保存请求，CommunityTask 调用
 * @param  save_allowed SAFE 且电机无输出、未回退
 */
void Dart_Param_Poll(bool save_allowed)
{
    uint8_t res;

    if (g_dart_param.save_req == 0U) {
        return;
    }
    g_dart_param.save_req = 0U;
#if DART_PARAM_STORE_ENABLE
    if (!save_allowed) {
        res = (uint8_t)DART_PARAM_RES_DENIED;
    } else {
        g_dart_param.busy = 1U;
        res = Dart_Param_Save();
        g_dart_param.busy = 0U;
        if (res == (uint8_t)DART_PARAM_RES_OK) {
            g_dart_param.save_cnt++;
        }
    }
#else
    (void)save_allowed;
    res = (uint8_t)DART_PARAM_RES_DISABLED;
#endif
    g_dart_param.last_result = res;
    (void)Log_Printf((res == (uint8_t)DART_PARAM_RES_OK) ? LOG_LVL_INFO : LOG_LVL_WARN,
                     "PARAM save res=%u seq=%lu slot=%ld", res,
                     (unsigned long)g_dart_param.seq, (long)g_dart_param.slot);
}
