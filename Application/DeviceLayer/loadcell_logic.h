/**
 ******************************************************************************
 * @file    loadcell_logic.h
 * @author  RobotPilots 镖架电控
 * @brief   测力纯逻辑：样本换算、断线/饱和判定、双路一致性、标定计算
 * @version V1.1
 * @date    2026-12-06
 ******************************************************************************
 * @attention
 *  本文件不依赖 HAL，可在 host_check 中单独编译检查。
 *  V1.1：每路按约 1 s 窗统计原始码峰峰值 pp_cnt 与采样率 rate_hz，
 *  只供观察，不参与判定；断线或卡低时两者清零。已标定通道的去皮/
 *  标定加锁(见第 4 条)。
 *  1. 换算：net = (raw - offset) * sign，force = net / scale_cnt_per_n。
 *     sign 使受拉为正；scale 为 0 表示未标定，此时样本不可用于力环。
 *  2. 两路测同一根绳两端，用于互校与冗余，不相加、不乘滑轮倍率。
 *     双路模式下两路都有效且差值在允许范围内才输出有效反馈；
 *     任一路缺失不按零力处理。
 *  3. 未去皮(tared=0)的通道不可用：去皮只能由操作手在无张力时触发，
 *     本模块不在受载状态自动清零。
 *  4. 装机后绳上始终有预紧力，零点只在台面标定时确定并存 Flash，
 *     上电载入后不再去皮。已标定通道的去皮/标定须先解锁，去皮还要求
 *     按现有标定算出的力不超过阈值(Lc_Tare_Check / Lc_Cal_Check)。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __LOADCELL_LOGIC_H
#define __LOADCELL_LOGIC_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported macro ------------------------------------------------------------*/
#define LC_RAW_MAX          (0x7FFFFF)    /* HX711 正向饱和码 */
#define LC_RAW_MIN          (-0x800000)   /* HX711 负向饱和码 */
#define LC_CH_NUM           (2U)          /* 测力通道数 */
#define LC_STAT_WIN_MS      (1000U)       /* 噪声/采样率统计窗 ms */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  单路标定(写入 Flash)
 */
typedef struct {
    int32_t offset;            /* 零点原始码 */
    float   scale_cnt_per_n;   /* 每牛码值，>0，0=未标定 */
    int8_t  sign;              /* +1/-1，使受拉为正 */
    uint8_t reserved[3];       /* 对齐保留，写 0 */
} lc_calib_t;

/**
 * @brief  单路运行状态(MemRW3 观察)
 */
typedef struct {
    lc_calib_t cal;            /* 标定参数 */
    int32_t  raw;              /* 最近原始码 */
    int32_t  net;              /* (raw-offset)*sign 码 */
    float    force_n;          /* 换算力 N，未标定为 0 */
    uint32_t seq;              /* 有效样本序号，递增 */
    uint32_t stamp_ms;         /* 最近有效样本时刻 ms */
    uint32_t timeout_cnt;      /* 断线次数(下降沿计) */
    uint32_t sat_cnt;          /* 饱和/超量程样本数 */
    uint32_t stuck_cnt;        /* DOUT 卡低丢弃数 */
    uint8_t  online;           /* 1:超时内有样本 */
    uint8_t  stuck;            /* 1:读后 DOUT 仍低 */
    uint8_t  saturated;        /* 1:最近样本饱和/超量程 */
    uint8_t  tared;            /* 1:已去皮或已载入零点 */
    uint32_t pp_cnt;           /* 近 1s 原始码峰峰值 */
    uint32_t rate_hz;          /* 近 1s 实测采样率 Hz */
    uint32_t win_start_ms;     /* 统计窗起点 ms */
    int32_t  win_min;          /* 窗内最小原始码 */
    int32_t  win_max;          /* 窗内最大原始码 */
    uint32_t win_cnt;          /* 窗内样本数 */
} lc_ch_t;

/**
 * @brief  力环反馈来源
 */
typedef enum {
    LC_FB_SEL_MEAN = 0,        /* 双路均值，须一致 */
    LC_FB_SEL_CH1,             /* 仅第 1 路 */
    LC_FB_SEL_CH2,             /* 仅第 2 路 */
    LC_FB_SEL_NUM,             /* 选项数 */
} lc_fb_sel_e;

/**
 * @brief  反馈无效原因
 */
typedef enum {
    LC_FB_OK = 0,              /* 有效 */
    LC_FB_CH1_BAD,             /* 第 1 路不可用 */
    LC_FB_CH2_BAD,             /* 第 2 路不可用 */
    LC_FB_MISMATCH,            /* 两路差超限 */
    LC_FB_SEL_BAD,             /* 来源选项非法 */
} lc_fb_reason_e;

/**
 * @brief  力环反馈(由 CommunityTask 生成，ControlTask 读取)
 */
typedef struct {
    uint8_t  valid;            /* 1:可用于力环 */
    uint8_t  reason;           /* lc_fb_reason_e */
    uint8_t  sel;              /* 本次来源 lc_fb_sel_e */
    uint8_t  reserved;         /* 保留 */
    float    force_n;          /* 反馈力 N */
    float    f1_n;             /* 第 1 路力 N */
    float    f2_n;             /* 第 2 路力 N */
    float    diff_n;           /* 两路差 F1-F2 N */
    uint32_t seq;              /* 组合样本序号 */
    uint32_t stamp_ms;         /* 较旧一路样本时刻 ms */
    uint32_t mismatch_cnt;     /* 两路差超限累计次数 */
} lc_fb_t;

/**
 * @brief  标定计算结果
 */
typedef enum {
    LC_CAL_OK = 1,             /* 成功 */
    LC_CAL_BAD_LOAD,           /* 载荷非法(<=0) */
    LC_CAL_OFFLINE,            /* 通道断线 */
    LC_CAL_NOT_TARED,          /* 未去皮 */
    LC_CAL_BAD_SIGN,           /* 净值<=0，方向反或未挂载 */
    LC_CAL_BUSY,               /* 正在平均或禁止操作 */
    LC_CAL_LOCKED,             /* 已标定通道未解锁 */
    LC_CAL_LOADED,             /* 受力超限，禁止去皮 */
} lc_cal_result_e;

/**
 * @brief  平均采集累加器
 */
typedef struct {
    int64_t  sum;              /* 原始码累加 */
    uint32_t cnt;              /* 已累加样本数 */
} lc_avg_t;

/* Exported functions --------------------------------------------------------*/
void     Lc_Ch_Init(lc_ch_t *ch);
bool     Lc_Calib_Valid(const lc_calib_t *cal);
void     Lc_Ch_Sample(lc_ch_t *ch, int32_t raw, bool stuck, uint32_t now, float force_max_n);
void     Lc_Ch_Timeout(lc_ch_t *ch, uint32_t now, uint32_t timeout_ms);
bool     Lc_Ch_Usable(const lc_ch_t *ch);
void     Lc_Feedback(const lc_ch_t *c1, const lc_ch_t *c2, uint8_t sel,
                     float cons_abs_n, float cons_rel, lc_fb_t *fb);
void     Lc_Avg_Reset(lc_avg_t *avg);
void     Lc_Avg_Add(lc_avg_t *avg, int32_t raw);
int32_t  Lc_Avg_Mean(const lc_avg_t *avg);
uint8_t  Lc_Cal_Compute(const lc_calib_t *cal, int32_t mean_raw, float load_n, float *scale_out);
uint8_t  Lc_Tare_Check(const lc_ch_t *ch, bool unlocked, float max_n);
uint8_t  Lc_Cal_Check(const lc_ch_t *ch, bool unlocked);

#endif /* __LOADCELL_LOGIC_H */
