/**
 ******************************************************************************
 * @file    dart_tune.h
 * @author  RobotPilots 镖架电控
 * @brief   调参接口：调试器写 g_dart_tune 下命令、改参数，读各轴 stat 判读
 * @version V0.4
 * @date    2026-12-10
 ******************************************************************************
 * @attention
 *  1. 仅 DART_TUNE_ENABLE=1(随 DART_TEST_MODE)时编译生效，比赛固件必须关闭。
 *  2. 命令：先写 axis 和该命令用到的字段，最后写 cmd；1 个控制周期内执行，
 *     cmd 自动清零，结果见 cmd_ok/deny。只在手动模式(S1 上)接受命令。
 *  3. 任一命令被受理即接管手动(active=1)：遥控摇杆/拨轮手动操作被忽略。
 *     写 enable=0、拨轮下拨、离开手动模式都会退出：点动/往返停止，
 *     运动中或找零中的轴原地保持，被 RELEASE 的轴恢复保持。
 *  4. 同一时刻只有一个点动或往返任务；新命令先停掉旧任务。
 *  5. 上膛(L 闭环 R 镜像)：储能必须为 RELEASED 且不在卸力/单侧状态；
 *     往返两端都不得超过 LOADER_POS_MID(空行程)；GOTO 超过 MID 时
 *     move_rpm=0 用 LOADER_SPEED_SLOW，否则按 move_rpm 但不超过
 *     LOADER_TUNE_SLOW_MAX(用于带载试提速，正式流程不受影响)；已找零点动向下越过 MID 即停。
 *     上膛 RELEASE 只在已找零且位置不超过 MID 时受理：越过 MID 后滑台
 *     靠电机顶住拉簧，失能即空放；未找零时位置不可信，一律拒绝。
 *     要让上膛无输出，先 GOTO 回 UP 再 RELEASE，或拨到安全档走受控回退。
 *  6. par[] 每周期截断到合法范围后写入三轴(所有模式都生效)，越界计
 *     par_clamped；掉电恢复 dart_config.h 宏值。par_dirty[轴] 为该轴与
 *     宏值不同的字段数，切比赛配置(调参接口被编译掉)前必须全为 0，
 *     否则调好的参数没写回宏，比赛固件会悄悄用回旧值。
 *  7. 观测量在各轴对象 s_loader_axis/s_tension_axis/s_yaw_axis 的 stat 中。
 *  8. par[].speed_max 为该轴运行最高转速(V0.4)，截断到 [100, *_SPEED_HARD_MAX]；
 *     目前只有变力上限高于默认值，上膛和 Yaw 只能调低。只影响之后受理的运动。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __DART_TUNE_H
#define __DART_TUNE_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"

/* Exported macro ------------------------------------------------------------*/
#define DART_TUNE_ENABLE        (DART_TEST_MODE)   /* 调参接口随测试模式 */
#define TUNE_JOG_MS_MAX         (10000U)           /* 点动最长 ms */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  调参对象轴
 */
typedef enum {
    TUNE_AXIS_LOADER = 0,   /* 上膛(L 闭环，R 镜像) */
    TUNE_AXIS_TENSION,      /* 变力 */
    TUNE_AXIS_YAW,          /* Yaw */
    TUNE_AXIS_NUM,          /* 轴数 */
} tune_axis_e;

/**
 * @brief  调参命令
 */
typedef enum {
    TUNE_CMD_NONE = 0,      /* 无 */
    TUNE_CMD_ZERO,          /* 1 单轴堵转找零，完成后回 home */
    TUNE_CMD_GOTO,          /* 2 移到 goto_pos，限速 move_rpm */
    TUNE_CMD_STOP,          /* 3 原地保持，停点动/往返 */
    TUNE_CMD_JOG,           /* 4 速度阶跃 jog_rpm 持续 jog_ms */
    TUNE_CMD_PINGPONG,      /* 5 在 pp_a/pp_b 间往返 */
    TUNE_CMD_RELEASE,       /* 6 本轴无输出，保留零点 */
    TUNE_CMD_NUM,           /* 命令总数 */
} tune_cmd_e;

/**
 * @brief  调参拒绝原因位
 */
typedef enum {
    TUNE_DENY_NOT_MANUAL = (1UL << 0),  /* 不在手动模式 */
    TUNE_DENY_AXIS       = (1UL << 1),  /* 轴编号非法 */
    TUNE_DENY_NOT_ZEROED = (1UL << 2),  /* 轴未找零 */
    TUNE_DENY_ENERGY     = (1UL << 3),  /* 上膛可能储能/卸力/单侧 */
    TUNE_DENY_REJECT     = (1UL << 4),  /* 轴拒绝(故障/找零中/失能) */
    TUNE_DENY_CMD        = (1UL << 5),  /* 命令号非法 */
    TUNE_DENY_PARAM      = (1UL << 6),  /* 点动/往返参数非法 */
    TUNE_DENY_RANGE      = (1UL << 7),  /* 目标越软限位或越 MID */
    TUNE_DENY_LOADED     = (1UL << 8),  /* 上膛越 MID/未找零不可失能 */
} tune_deny_e;

/**
 * @brief  单轴在线参数(写即生效，下一周期截断后写入轴)
 */
typedef struct {
    float    pos_kp;          /* 位置环 rpm/count，0~5 */
    float    spd_kp;          /* 速度环 raw/rpm，0~100 */
    float    spd_ki;          /* 速度环积分系数，0~10 */
    float    spd_imax;        /* 积分累计限幅，0~100000 */
    float    arrive_err;      /* 到位误差 count，1~200000 */
    float    arrive_speed;    /* 到位转速 rpm，1~2000 */
    uint32_t arrive_hold_ms;  /* 到位持续 ms，0~5000 */
    float    zero_speed;      /* 找零转速 rpm，符号固定 */
    float    zero_out_max;    /* 找零电流限幅 raw */
    float    zero_kp;         /* 找零速度环 Kp，0~20 */
    float    zero_ki;         /* 找零速度环 Ki，0~5 */
    float    zero_imax;       /* 找零积分限幅，0~100000 */
    float    stall_out_min;   /* 堵转电流门限 raw */
    float    stall_speed_max; /* 堵转转速门限 rpm，0~500 */
    float    speed_max;       /* 最高转速 rpm，100~硬上限 */
} tune_axis_par_t;

/**
 * @brief  调参控制块(调试器读写)
 */
typedef struct {
    /* 命令(写) */
    uint8_t  enable;          /* 只读为主；写 0 退出接管 */
    uint8_t  axis;            /* 命令对象 tune_axis_e */
    uint8_t  cmd;             /* 写命令号，执行后清零 */
    uint8_t  cmd_last;        /* 最近执行的命令号 */
    uint8_t  cmd_ok;          /* 1 已执行 0 被拒 */
    uint32_t cmd_cnt;         /* 已处理命令数 */
    uint32_t deny;            /* 最近拒绝原因 tune_deny_e */
    int32_t  goto_pos;        /* GOTO 目标 count */
    float    move_rpm;        /* GOTO/往返限速 rpm，0=默认 */
    float    jog_rpm;         /* 点动转速 rpm，逻辑方向 */
    float    jog_out_max;     /* 点动电流限幅 raw，>0 */
    uint32_t jog_ms;          /* 点动时长 ms，1~10000 */
    int32_t  pp_a;            /* 往返端点 A count */
    int32_t  pp_b;            /* 往返端点 B count */
    uint32_t pp_dwell_ms;     /* 端点停留 ms */
    /* 任务状态(读) */
    uint8_t  active;          /* 1 已接管手动 */
    uint8_t  job;             /* 0无 4点动 5往返 */
    uint8_t  job_axis;        /* 任务所在轴 */
    uint8_t  pp_to_b;         /* 1 正去 B 0 正去 A */
    uint32_t pp_count;        /* 往返已到位单程数 */
    /* 参数(写即生效，下标同 tune_axis_e) */
    tune_axis_par_t par[TUNE_AXIS_NUM];
    uint32_t par_clamped;     /* 参数越界截断次数 */
    uint8_t  par_dirty[TUNE_AXIS_NUM]; /* 与宏值不同的字段数 */
} dart_tune_t;

/* Exported variables --------------------------------------------------------*/
extern volatile dart_tune_t g_dart_tune;

/* Exported functions --------------------------------------------------------*/
bool Dart_Tune_Run(bool manual_mode, bool loader_safe, uint32_t now);
void Dart_Tune_Stop(void);

#endif /* __DART_TUNE_H */
