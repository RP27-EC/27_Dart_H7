/**
 ******************************************************************************
 * @file    force_ctrl.h
 * @author  RobotPilots 镖架电控
 * @brief   发射前力闭环(锁止后微调预紧)纯逻辑状态机
 * @version V1.1
 * @date    2026-11-29
 ******************************************************************************
 * @attention
 *  依据笔记《力闭环代码实现思路(由推导得出的结果)》(现行草案)。不依赖 HAL。
 *  1. 控制量：锁止位拉力 F大。每发冻结目标力和参数，只在新的有效样本上
 *     推进；陈旧样本不推进控制、也不累计稳定时间。
 *     V1.1：每凑满 avg_num 个新样本才得到一次"测量值"(去掉最大、最小后
 *     取平均)，所有判断都用测量值，单个尖峰不会直接触发修正。
 *  2. 输出是变力轴相对本发基准位置的累计修正 trim(count)，由调用方交给
 *     位置/速度内环(Mech_Axis_Request_Move)。每次修正后等轴到位并静置，
 *     再取到位之后的新样本判断。
 *  3. 单向逼近：力不足时按比例向拉紧方向修正；超调越过目标带上沿时，
 *     先多退 backoff_cnt 到目标下方，再重新逼近，回退次数受限。
 *  4. 就绪：误差持续 settle_ms 在 ±tol 内。就绪后漂移超过 hold_drift 或
 *     保持超过 hold_max_ms 撤销就绪并重调，重调次数受限。
 *     SETTLE 出带、READY 漂移都要连续 FORCE_OUT_CONFIRM 次测量值确认才
 *     动作；只出现一次时 SETTLE 重新计时、READY 保持不动。
 *     ADJUST(每次修正静置后的首个测量值)直接按误差修正，不再确认。
 *  5. 失败(参数非法、测力无效/陈旧、超时、修正超限、回退/重调超限、
 *     轴异常)锁存为 FAULT，不能自动当作成功；测力掉线不降级为位置模式。
 *  6. FAULT 只停止继续追力，不规定电机断电或退回；轴保持在当前目标。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __FORCE_CTRL_H
#define __FORCE_CTRL_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported macro ------------------------------------------------------------*/
#define FORCE_AVG_MAX        (8U)   /* 每次判定样本数上限 */
#define FORCE_AVG_DEFAULT    (6U)   /* avg_num=0 时的样本数 */
#define FORCE_OUT_CONFIRM    (2U)   /* 出带确认次数(测量值) */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  力环状态
 */
typedef enum {
    FORCE_ST_IDLE = 0,       /* 未启用 */
    FORCE_ST_WAIT_MOVE,      /* 等轴到位并静置 */
    FORCE_ST_ADJUST,         /* 等新样本并修正 */
    FORCE_ST_SETTLE,         /* 目标带内计时 */
    FORCE_ST_READY,          /* 就绪，监视漂移 */
    FORCE_ST_FROZEN,         /* 释放前冻结 */
    FORCE_ST_FAULT,          /* 失败锁存 */
} force_state_e;

/**
 * @brief  失败原因
 */
typedef enum {
    FORCE_ERR_NONE = 0,      /* 无 */
    FORCE_ERR_PARAM,         /* 参数未配置/非法 */
    FORCE_ERR_SENSOR,        /* 测力无效或陈旧 */
    FORCE_ERR_TIMEOUT,       /* 调节超时 */
    FORCE_ERR_TRIM_LIMIT,    /* 累计修正超限 */
    FORCE_ERR_BACKOFF,       /* 超调回退次数超限 */
    FORCE_ERR_RELOCK,        /* 就绪后重调次数超限 */
    FORCE_ERR_AXIS,          /* 轴拒绝或被外部接管 */
    FORCE_ERR_CANCEL,        /* 上层取消 */
} force_err_e;

/**
 * @brief  力环参数(每发启动时冻结)
 */
typedef struct {
    float    tol_n;              /* 目标带半宽 N，>0 */
    float    hold_drift_n;       /* 就绪后允许漂移 N，>=tol */
    float    kp_cnt_per_n;       /* 每 N 误差修正 count，>0 */
    int32_t  step_max_cnt;       /* 单次修正上限 count，>0 */
    int32_t  trim_max_cnt;       /* 累计修正上限 count，>0 */
    int32_t  backoff_cnt;        /* 超调回退附加量 count，>=0 */
    uint8_t  backoff_max;        /* 回退次数上限 */
    uint8_t  relock_max;         /* 就绪后重调次数上限 */
    int8_t   dir_sign;           /* +1:位置增大力增大，-1 相反 */
    uint8_t  avg_num;            /* 判定样本数 1~8，0=默认6 */
    uint32_t settle_ms;          /* 目标带内持续 ms，>0 */
    uint32_t move_settle_ms;     /* 每次到位后静置 ms */
    uint32_t adjust_timeout_ms;  /* 单次调节最长 ms，>0 */
    uint32_t hold_max_ms;        /* 就绪最长保持 ms，>0 */
    uint32_t fresh_ms;           /* 样本新鲜度 ms，>0 */
} force_param_t;

/**
 * @brief  力反馈输入
 */
typedef struct {
    bool     valid;          /* 测力可用 */
    float    force_n;        /* 反馈力 N */
    uint32_t seq;            /* 样本序号，变化即新样本 */
    uint32_t stamp_ms;       /* 样本时刻 ms */
} force_fb_t;

/**
 * @brief  力环运行对象
 */
typedef struct {
    force_state_e state;     /* 当前状态 */
    force_err_e   err;       /* 失败/取消原因 */
    force_param_t p;         /* 本发冻结参数 */
    float    target_n;       /* 本发目标力 N */
    int32_t  trim;           /* 累计修正 count */
    uint32_t start_ms;       /* 本轮调节起始 ms */
    uint32_t phase_ms;       /* 静置/稳定计时起点 ms */
    uint32_t ready_ms;       /* 进入就绪时刻 ms */
    uint32_t min_stamp_ms;   /* 有效样本最早时刻 ms */
    uint32_t last_seq;       /* 已处理样本序号 */
    uint8_t  backoffs;       /* 已回退次数 */
    uint8_t  relocks;        /* 已重调次数 */
    bool     have_f0;        /* 已记录首个力值 */
    float    f0_n;           /* 微调前首个力 F大0 N */
    float    last_n;         /* 最近测量值 N */
    float    last_err_n;     /* 最近误差 目标-测量 N */
    uint32_t moves;          /* 已发出修正次数 */
    float    raw_n;          /* 最近单个样本 N */
    float    win[FORCE_AVG_MAX]; /* 本组样本 N */
    uint8_t  win_cnt;        /* 本组已收样本数 */
    uint8_t  avg_num;        /* 本发判定样本数 */
    uint8_t  out_cnt;        /* 连续出带测量次数 */
    uint8_t  reserved;       /* 对齐保留 */
    uint32_t meas_cnt;       /* 已得到测量值次数 */
} force_ctrl_t;

/* Exported functions --------------------------------------------------------*/
bool Force_Param_Valid(const force_param_t *p, float target_n);
void Force_Ctrl_Reset(force_ctrl_t *fc);
bool Force_Ctrl_Start(force_ctrl_t *fc, const force_param_t *p, float target_n, uint32_t now);
bool Force_Ctrl_Step(force_ctrl_t *fc, const force_fb_t *fb, bool axis_ready,
                     uint32_t now, int32_t *trim_out);
void Force_Ctrl_Abort(force_ctrl_t *fc, force_err_e err);
void Force_Ctrl_Cancel(force_ctrl_t *fc);
void Force_Ctrl_Freeze(force_ctrl_t *fc);
bool Force_Ctrl_Is_Active(const force_ctrl_t *fc);
bool Force_Ctrl_Is_Ready(const force_ctrl_t *fc);

#endif /* __FORCE_CTRL_H */
