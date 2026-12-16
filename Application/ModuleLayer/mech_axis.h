/**
 ******************************************************************************
 * @file    mech_axis.h
 * @author  RobotPilots 镖架电控
 * @brief   单电机位置轴：堵转找零、串级位置控制、到位/超时/堵转判定
 * @version V0.7
 * @date    2026-12-17
 ******************************************************************************
 * @attention
 *  上膛、变力、Yaw 三个机构共用本对象，差异只在配置表。
 *  V0.2：到位判定与找零/堵转参数复制到 RAM 可在线改；新增运动统计 stat
 *        (只观测，不参与控制)；调试速度模式可在未找零时以限幅点动。
 *  1. 逻辑位置 pos = dir_sign * (encoder_sum - zero_ref)，单位 count；
 *     逻辑转速与输出同样乘 dir_sign，安装方向只改配置。
 *  2. 只在 ControlTask 中调用 Step 与各请求函数(单一写者)。
 *  3. 到位判定要求误差与转速同时满足并持续 arrive_hold_ms，
 *     不以单次误差为零判定到位。
 *  4. 电机离线时轴进入 FAULT/OFFLINE 并失去零点，必须重新找零。
 *  5. home_pos 在初始化时从配置表复制到 RAM，调试器改写后下次找零或
 *     Mech_Axis_Request_Home 即按新值回转；掉电恢复为配置值。
 *  6. TUNE_SPEED 只供调参：纯速度环，到达软限位方向即转为保持。
 *  7. 软限位 pos_min/pos_max 同样复制到 RAM，测量新行程时可用调试器临时放宽。
 *  8. 运动超时 = max(配置下限, 距离/限速 x 1.5 + 1s)，长行程低速不会误报超时。
 *  9. HOLD 时若目标与位置相差超过 hold_stall_err 且满足堵转条件，判为卡死；
 *     正常顶着负载保持(误差小)不误报。点动目标最多超前实际位置 jog_lead_max。
 * 10. 离线故障优先级最高，可覆盖已有的其它故障。
 * 11. arrive_* / zero_speed / zero_out_max / stall_* 初始化时从配置表复制，
 *     之后到位判定、找零和堵转判定只用 RAM 值；掉电恢复配置值。
 * 12. stat 每 1ms 更新：一次运动从 Request_Move 受理开始，到 ARRIVED 或
 *     FAULT 结束时把本次结果写入 last_*；中途 Hold/新请求则本次作废。
 * 13. TUNE_SPEED 未找零时不受软限位约束，只靠 tune_out_max 限电流和
 *     调用方限时；已找零时仍在软限位处转为保持。
 * 14. 保持死区(V0.3，V0.6 起 HOLD 也用)：hold_band>0 时，ARRIVED/HOLD 下 |误差|≤hold_band 且
 *     |转速|≤arrive_speed 即松开(输出 0、清积分)，由机构自锁承载；
 *     |误差|>2×hold_band 时恢复位置闭环。用于自锁丝杆，避免静摩擦下
 *     速度环积分饱和造成大保持电流。2×hold_band 须小于 arrive_err，
 *     否则松开后会掉出到位带。hold_band=0 时行为与 V0.2 相同。
 *     V0.7 停稳冻结：freeze_band>0(且 hold_band=0)时，ARRIVED/HOLD 下
 *     |误差|≤freeze_band 且 |转速|≤arrive_speed 即不再追位置误差，速度环
 *     目标取 0，静止时积分不变，保留当时的出力；|误差|>2×freeze_band
 *     恢复位置闭环。用于不能松手的带载轴，避免静摩擦下积分来回推动
 *     造成抖动。2×freeze_band 须小于 arrive_err。
 * 15. 故障转保持(V0.4)：Mech_Axis_Recover_Hold 把堵转/超时故障清掉并转
 *     HOLD，目标仍是故障位置、PID 不复位，输出连续；离线故障不可恢复。
 *     供上膛带载中途故障后受控回退，避免 Clear_Fault 失能导致回弹。
 * 16. 运行最高转速(V0.5)：speed_max 初始化为 cfg->speed_max，之后所有
 *     默认限速和 Request_Move 截断都用它；调参可在线改(上限由调用方
 *     截断)，只影响此后受理的运动，进行中的运动保持原限速。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __MECH_AXIS_H
#define __MECH_AXIS_H

/* Includes ------------------------------------------------------------------*/
#include "dart_config.h"
#include "dart_motor.h"
#include "pid.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  轴运行状态
 */
typedef enum {
    MECH_AXIS_DISABLED = 0,  /* 无输出，跟踪当前位置 */
    MECH_AXIS_ZEROING,       /* 转速环堵转找零 */
    MECH_AXIS_HOLD,          /* 位置保持(含点动) */
    MECH_AXIS_MOVING,        /* 运动到目标中 */
    MECH_AXIS_ARRIVED,       /* 已到位稳定 */
    MECH_AXIS_TUNE_SPEED,    /* 调试：纯速度环 */
    MECH_AXIS_FAULT,         /* 故障，见 err */
} mech_axis_status_e;

/**
 * @brief  轴故障原因
 */
typedef enum {
    MECH_AXIS_ERR_NONE = 0,      /* 无 */
    MECH_AXIS_ERR_ZERO_TIMEOUT,  /* 找零超时 */
    MECH_AXIS_ERR_MOVE_TIMEOUT,  /* 运动超时 */
    MECH_AXIS_ERR_STALL,         /* 运动中堵转 */
    MECH_AXIS_ERR_OFFLINE,       /* 电机离线 */
} mech_axis_err_e;

/**
 * @brief  找零方式
 */
typedef enum {
    MECH_AXIS_ZERO_STALL = 0,    /* 转速环堵转找零(26 做法) */
    MECH_AXIS_ZERO_MANUAL,       /* 仅人工零点 */
} mech_axis_zero_mode_e;

/**
 * @brief  轴配置(常量表)
 */
typedef struct {
    dart_motor_id_e motor_id;     /* 电机编号 */
    int8_t   dir_sign;            /* 逻辑方向 +1/-1 */
    float    out_max;             /* 输出限幅 raw */
    float    speed_max;           /* 默认转速上限 rpm */
    int32_t  pos_min;             /* 软限位下限 count */
    int32_t  pos_max;             /* 软限位上限 count */
    mech_axis_zero_mode_e zero_mode; /* 找零方式 */
    float    zero_speed;          /* 找零转速 rpm，含方向 */
    float    zero_out_max;        /* 找零输出限幅 raw */
    float    zero_spd_kp;         /* 找零速度环 Kp */
    float    zero_spd_ki;         /* 找零速度环 Ki */
    float    zero_spd_imax;       /* 找零速度环积分限幅 */
    uint32_t zero_timeout_ms;     /* 找零超时 ms */
    bool     home_after_zero;     /* 找零后自动去 home */
    int32_t  home_pos;            /* 找零后回转位初值 count */
    float    arrive_err;          /* 到位误差 count */
    float    arrive_speed;        /* 到位转速 rpm */
    uint32_t arrive_hold_ms;      /* 到位持续 ms */
    uint32_t move_timeout_ms;     /* 运动超时下限 ms */
    int32_t  hold_stall_err;      /* 保持卡死判定误差 count */
    int32_t  jog_lead_max;        /* 点动目标最大超前 count */
    bool     stall_check_in_move; /* 运动中检测堵转 */
    float    stall_out_min;       /* 堵转 |输出|下限 raw */
    float    stall_speed_max;     /* 堵转 |转速|上限 rpm */
    uint32_t stall_hold_ms;       /* 堵转持续 ms */
    bool     hold_on_fault;       /* 故障时保持位置 */
    float    pos_kp;              /* 位置环 Kp */
    float    spd_kp;              /* 速度环 Kp */
    float    spd_ki;              /* 速度环 Ki */
    float    spd_imax;            /* 速度环积分限幅 */
    int32_t  hold_band;           /* 到位/保持松开死区，0关 */
    int32_t  freeze_band;         /* 停稳冻结积分的误差带 count，0关 */
} mech_axis_cfg_t;

/**
 * @brief  运动统计(只读观测，调参判读用)
 */
typedef struct {
    uint32_t move_cnt;       /* 到位完成次数 */
    uint32_t fail_cnt;       /* 运动中故障次数 */
    uint8_t  last_ok;        /* 1 上次到位 0 上次故障 */
    int32_t  last_dist;      /* 上次距离 count，带符号 */
    uint32_t last_ms;        /* 受理到到位 ms，含持续 */
    uint32_t last_in_ms;     /* 受理到首进到位带 ms */
    int32_t  last_over;      /* 冲过目标 count，≥0 */
    float    last_spd_peak;  /* |转速|峰值 rpm */
    float    last_out_peak;  /* |电流指令|峰值 raw */
    uint32_t last_sat_ms;    /* 电流顶限幅时长 ms */
    int32_t  last_end_err;   /* 到位时目标-实际 count */
    int32_t  hold_err_max;   /* 到位后|误差|峰值 count */
    uint32_t zero_cnt;       /* 找零成功次数 */
    int32_t  zero_raw;       /* 最近零点原始累计 count */
    uint32_t spd_rise_ms;    /* 速度阶跃到90%用时 ms */
    float    spd_peak;       /* 速度阶跃同向峰值 rpm */
    float    spd_out_peak;   /* 速度阶跃|电流|峰值 raw */
    uint32_t spd_sat_ms;     /* 速度阶跃顶限幅 ms */
} mech_axis_stat_t;

/**
 * @brief  轴运行对象
 */
typedef struct {
    const mech_axis_cfg_t *cfg;   /* 配置表 */
    pid_ctrl_t pos_pid;           /* 位置环 */
    pid_ctrl_t spd_pid;           /* 速度环 */
    pid_ctrl_t zero_pid;          /* 找零专用速度环 */
    mech_axis_status_e status;    /* 当前状态 */
    mech_axis_err_e err;          /* 故障原因 */
    bool     zeroed;              /* 零点有效 */
    int32_t  zero_ref;            /* 零点处原始累计 count */
    int32_t  pos;                 /* 逻辑位置 count */
    float    speed;               /* 逻辑转速 rpm */
    int32_t  target;              /* 逻辑目标 count */
    int32_t  home_pos;            /* 找零后回转位 count，可在线改 */
    int32_t  pos_min;             /* 软限位下限 count，可在线改 */
    int32_t  pos_max;             /* 软限位上限 count，可在线改 */
    uint32_t move_timeout;        /* 本次运动超时 ms(按距离算) */
    float    tune_speed;          /* 调试速度模式目标 rpm */
    float    speed_limit;         /* 本次转速上限 rpm */
    float    speed_max;           /* 运行最高转速 rpm，可在线改 */
    float    output;              /* 逻辑输出 raw */
    uint32_t phase_tick;          /* 找零/运动起始 ms */
    uint32_t settle_tick;         /* 到位条件起始 ms */
    bool     settle_active;       /* 到位条件成立中 */
    uint32_t stall_tick;          /* 堵转条件起始 ms */
    bool     stall_active;        /* 堵转条件成立中 */
    float    arrive_err;          /* 到位误差 count，可在线改 */
    float    arrive_speed;        /* 到位转速 rpm，可在线改 */
    uint32_t arrive_hold_ms;      /* 到位持续 ms，可在线改 */
    float    zero_speed;          /* 找零转速 rpm，可在线改 */
    float    zero_out_max;        /* 找零限幅 raw，可在线改 */
    float    stall_out_min;       /* 堵转电流门限 raw */
    float    stall_speed_max;     /* 堵转转速门限 rpm */
    float    tune_out_max;        /* 速度调试限幅 raw */
    int32_t  hold_band;           /* 松开死区 count，可在线改 */
    bool     hold_relaxed;        /* 1 已松开(输出0) */
    int32_t  freeze_band;         /* 冻结误差带 count，可在线改 */
    bool     hold_frozen;         /* 1 已停稳，积分冻结 */
    mech_axis_stat_t stat;        /* 运动统计，只读 */
    bool     mv_on;               /* 统计：运动进行中 */
    bool     mv_in;               /* 统计：已进过到位带 */
    int8_t   mv_dir;              /* 统计：运动方向 ±1 */
    uint32_t mv_tick;             /* 统计：受理时刻 ms */
    uint32_t mv_ms;               /* 统计：已用时 ms */
    int32_t  mv_dist;             /* 统计：本次距离 count */
    int32_t  mv_over;             /* 统计：冲过量 count */
    float    mv_spd_peak;         /* 统计：转速峰值 rpm */
    float    mv_out_peak;         /* 统计：电流峰值 raw */
    uint32_t mv_sat_ms;           /* 统计：顶限幅 ms */
    uint32_t mv_in_ms;            /* 统计：首进带 ms */
    uint32_t spd_tick;            /* 统计：速度阶跃起始 ms */
    bool     spd_new;             /* 统计：待记录阶跃起点 */
} mech_axis_t;

/* Exported functions --------------------------------------------------------*/
void Mech_Axis_Init(mech_axis_t *axis, const mech_axis_cfg_t *cfg);
void Mech_Axis_Step(mech_axis_t *axis, uint32_t now);
void Mech_Axis_Enable(mech_axis_t *axis);
void Mech_Axis_Disable(mech_axis_t *axis);
bool Mech_Axis_Request_Zero(mech_axis_t *axis, uint32_t now);
bool Mech_Axis_Request_Move(mech_axis_t *axis, int32_t target, float speed_limit, uint32_t now);
void Mech_Axis_Hold(mech_axis_t *axis);
bool Mech_Axis_Request_Home(mech_axis_t *axis, uint32_t now);
bool Mech_Axis_Tune_Speed(mech_axis_t *axis, float speed_rpm, float out_max);
void Mech_Axis_Jog(mech_axis_t *axis, int32_t delta);
void Mech_Axis_Set_Zero_Here(mech_axis_t *axis);
void Mech_Axis_Force_Fault(mech_axis_t *axis, mech_axis_err_e err);
void Mech_Axis_Clear_Fault(mech_axis_t *axis);
bool Mech_Axis_Recover_Hold(mech_axis_t *axis);
bool Mech_Axis_Is_At(const mech_axis_t *axis, int32_t pos);
bool Mech_Axis_Is_Ready(const mech_axis_t *axis);
bool Mech_Axis_Is_Ready_Band(const mech_axis_t *axis, float err_band, float speed_band);
uint32_t Mech_Axis_Move_Timeout(const mech_axis_t *axis, int32_t dist, float speed_rpm);

#endif /* __MECH_AXIS_H */
