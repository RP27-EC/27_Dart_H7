/**
 ******************************************************************************
 * @file    dart_param.h
 * @author  RobotPilots 镖架电控
 * @brief   Flash 参数保存：测力标定与力闭环配置
 * @version V1.0
 * @date    2026-11-16
 ******************************************************************************
 * @attention
 *  1. 保存内容：两路测力标定(offset/scale/sign)、反馈来源与一致性阈值、
 *     力闭环配置 g_force_cfg。其余参数仍以 dart_config.h 为准。
 *  2. 上电 Dart_Param_Init 读取最新有效记录并覆盖默认值；无记录或版本
 *     (DART_PARAM_VERSION)不符时保持默认值，load_result 说明原因。
 *  3. 保存：调试器写 g_dart_param.save_req=1，CommunityTask 执行。
 *     只在 SAFE 且电机无输出、未在受控回退时允许，否则拒绝(结果 2)。
 *     WARNING: 扇区满时先擦除，CPU 停顿典型 1.1 s、最大 2.2 s(见 drv_flash.h)。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DART_PARAM_H
#define __DART_PARAM_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  保存/载入结果
 */
typedef enum {
    DART_PARAM_RES_NONE = 0,     /* 未执行 */
    DART_PARAM_RES_OK,           /* 成功 */
    DART_PARAM_RES_DENIED,       /* 非安全状态，拒绝保存 */
    DART_PARAM_RES_ERASE_FAIL,   /* 擦除失败 */
    DART_PARAM_RES_PROG_FAIL,    /* 写入失败 */
    DART_PARAM_RES_VERIFY_FAIL,  /* 回读校验失败 */
    DART_PARAM_RES_DISABLED,     /* 编译开关关闭 */
    DART_PARAM_RES_EMPTY,        /* 载入：扇区为空，用默认值 */
    DART_PARAM_RES_NO_VALID,     /* 载入：无本版本有效记录 */
} dart_param_res_e;

/**
 * @brief  调试器控制块
 */
typedef struct {
    uint8_t  save_req;       /* 写 1 保存一次 */
    uint8_t  busy;           /* 只读 1:正在擦写 */
    uint8_t  last_result;    /* 只读 最近保存结果 */
    uint8_t  load_result;    /* 只读 上电载入结果 */
    uint32_t save_cnt;       /* 只读 本次上电保存成功次数 */
    uint32_t seq;            /* 只读 当前记录序号 */
    int32_t  slot;           /* 只读 当前记录槽号，-1 无 */
    uint32_t bad_slots;      /* 只读 校验失败槽数 */
    uint32_t erase_cnt;      /* 只读 本次上电擦除次数 */
} dart_param_cmd_t;

/* Exported variables --------------------------------------------------------*/
extern volatile dart_param_cmd_t g_dart_param;

/* Exported functions --------------------------------------------------------*/
void Dart_Param_Init(void);
void Dart_Param_Poll(bool save_allowed);

#endif /* __DART_PARAM_H */
