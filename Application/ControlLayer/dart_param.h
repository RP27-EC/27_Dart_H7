/**
 ******************************************************************************
 * @file    dart_param.h
 * @author  RobotPilots 镖架电控
 * @brief   Flash 参数保存：测力标定、力闭环配置、累计测试次数、每发预设表
 * @version V1.6
 * @date    2026-11-29
 ******************************************************************************
 * @attention
 *  1. 保存内容：两路测力标定(offset/scale/sign)、反馈来源与一致性阈值、
 *     力闭环配置 g_force_cfg、Yaw/变力每发预设表(含 ALL 偏置，V1.6)。
 *     其余参数仍以 dart_config.h 为准。
 *  2. 上电 Dart_Param_Init 读取最新有效记录并覆盖默认值；无记录或版本
 *     (DART_PARAM_VERSION)不符时保持默认值，load_result 说明原因。
 *     预设表载入时再过一次软限位检查，不合格整组用配置表默认值，
 *     preset_load=2 并写日志。
 *  3. 保存：调试器写 g_dart_param.save_req=1，或串口屏 sys 页二次确认
 *     保存(Dart_Param_Request_Save)，CommunityTask 执行。
 *     只在 SAFE 且电机无输出、未在受控回退时允许，否则拒绝(结果 2)。
 *     WARNING: 扇区满时先擦除，CPU 停顿典型 1.1 s、最大 2.2 s(见 drv_flash.h)。
 *  4. 累计测试次数 g_shot_total.total：每次释放 +1(Dart_Param_Shot_Inc)，
 *     也可用调试器直接写初值。与 Flash 中的值不同且静置
 *     SHOT_TOTAL_SAVE_DELAY_MS 后，在同样的安全条件下自动保存。
 *     自动保存只更新计数，测力/力闭环部分沿用 Flash 中已有内容，
 *     不会把 RAM 中未保存的调参结果写进去。没回到 SAFE 就断电，
 *     这段时间的计数会丢。
 *  5. 布局版本 3 在 2 的载荷后加了计数，版本 4 再加预设表，版本 5 把 Yaw 由角度改为 mm。上电找不到
 *     V5 记录时依次尝试 V4、V3、V2 记录(load_result=OLD_OK)：已有部分照常
 *     载入，缺的部分(V4 的 Yaw 角度作废，V3 缺预设表，V2 还缺计数)用默认值。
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
    DART_PARAM_RES_OLD_OK,       /* 载入：旧版记录，缺项用默认 */
    DART_PARAM_RES_WDG_ON,       /* 看门狗超时短，禁止写 */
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
    uint32_t done_cnt;       /* 只读 手动保存已处理次数 */
    uint8_t  preset_load;    /* 只读 0默认 1载入 2越界用默认 */
    uint8_t  reserved[3];    /* 对齐保留 */
} dart_param_cmd_t;

/**
 * @brief  累计测试次数
 */
typedef struct {
    uint32_t total;          /* 累计释放次数，可写初值 */
    uint32_t saved;          /* 只读 Flash 中的值 */
    uint8_t  last_result;    /* 只读 最近自动保存结果 */
    uint32_t auto_save_cnt;  /* 只读 本次上电自动保存次数 */
} dart_shot_total_t;

/* Exported variables --------------------------------------------------------*/
extern volatile dart_param_cmd_t g_dart_param;
extern volatile dart_shot_total_t g_shot_total;

/* Exported functions --------------------------------------------------------*/
void Dart_Param_Init(void);
void Dart_Param_Poll(bool save_allowed);
void Dart_Param_Shot_Inc(void);
void Dart_Param_Request_Save(void);

#endif /* __DART_PARAM_H */
