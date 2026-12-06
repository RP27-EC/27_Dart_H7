/**
 ******************************************************************************
 * @file    loadcell.h
 * @author  RobotPilots 镖架电控
 * @brief   双路 HX711 测力设备(采样、去皮、标定、力环反馈)
 * @version V1.1
 * @date    2026-12-06
 ******************************************************************************
 * @attention
 *  硬件：S 型 50kg 拉压传感器 x2 测同一根拉绳两端，各配一块 HX711；
 *  第 1 路 SCK PC10 / DOUT PC11，第 2 路 SCK PE14 / DOUT PB9(扩展 IO)。
 *  驱动与台面标定流程来自 HX711_Test_H7(2026-11-16 第 1 路台面标定通过)。
 *  1. Loadcell_Poll 只在 CommunityTask(10ms)调用；读一次关中断约 50us。
 *  2. 去皮/标定由调试器写 g_loadcell_cmd 触发，取 LOADCELL_AVG_NUM 个样本
 *     平均；储能或单发流程中拒绝去皮。
 *  3. 零点、标定与反馈来源随 Flash 参数保存(dart_param)，上电载入即用。
 *     WARNING: 装机后绳上始终有预紧力，没有无张力状态，不能再去皮；
 *     去皮会把预紧力当零点，之后读数整体偏小。零点只在台面(传感器
 *     未挂绳)标定时确定。已标定通道去皮/标定前须写 unlock=0xA5，
 *     且去皮时按现有标定算出的力须 ≤LOADCELL_TARE_MAX_N；换传感器时
 *     先把该路 scale 写 0，再按首次标定流程做。
 *  4. Loadcell_Get_Feedback 可在 ControlTask 调用，内部临界区拷贝。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __LOADCELL_H
#define __LOADCELL_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"
#include "loadcell_logic.h"

/* Exported macro ------------------------------------------------------------*/
#define LOADCELL_CH_NUM     (LC_CH_NUM)   /* 测力通道数 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  单路测力样本(兼容旧接口)
 */
typedef struct {
    float    force_n;       /* 标定后拉力 N */
    int32_t  raw;           /* 原始码 */
    uint32_t stamp_ms;      /* 采样时刻 ms */
    uint32_t seq;           /* 样本序号，递增 */
    bool     valid;         /* 可用于力环 */
} loadcell_sample_t;

/**
 * @brief  测力可保存参数
 */
typedef struct {
    lc_calib_t cal[LC_CH_NUM];  /* 两路标定 */
    uint8_t    fb_sel;          /* lc_fb_sel_e */
    uint8_t    reserved[3];     /* 对齐保留 */
    float      cons_abs_n;      /* 双路差绝对允许 N */
    float      cons_rel;        /* 双路差相对允许 */
} loadcell_param_t;

/**
 * @brief  调试器命令(写后由程序清零)
 */
typedef struct {
    uint8_t tare_req;       /* 写 1/2/3：去皮第1/2/两路 */
    uint8_t cal_req;        /* 写 1/2/3：标定第1/2/两路 */
    uint8_t busy;           /* 只读 1:正在平均 */
    uint8_t last_result;    /* 只读 lc_cal_result_e，0 无 */
    float   cal_load_n;     /* 标定载荷 N，须 >0 */
    uint8_t fb_sel;         /* 反馈来源 lc_fb_sel_e */
    uint8_t unlock;         /* 写 0xA5 解锁一次，用后清零 */
    uint8_t reserved[2];    /* 对齐保留 */
    float   cons_abs_n;     /* 双路差绝对允许 N */
    float   cons_rel;       /* 双路差相对允许 */
} loadcell_cmd_t;

/* Exported variables --------------------------------------------------------*/
extern lc_ch_t g_loadcell[LC_CH_NUM];
extern lc_fb_t g_loadcell_fb;
extern volatile loadcell_cmd_t g_loadcell_cmd;

/* Exported functions --------------------------------------------------------*/
void Loadcell_Init(void);
void Loadcell_Poll(uint32_t now);
void Loadcell_Set_Tare_Allowed(bool allowed);
bool Loadcell_Get(uint8_t ch, loadcell_sample_t *sample);
void Loadcell_Get_Feedback(lc_fb_t *fb);
void Loadcell_Get_Param(loadcell_param_t *param);
void Loadcell_Apply_Param(const loadcell_param_t *param);

#endif /* __LOADCELL_H */
