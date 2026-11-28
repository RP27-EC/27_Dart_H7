/**
 ******************************************************************************
 * @file    yaw.c
 * @author  RobotPilots 镖架电控
 * @brief   平 Yaw 瞄准轴实现
 * @version V0.2
 * @date    2026-11-28
 ******************************************************************************
 * @attention
 *  找零仿照 26 国赛：独立速度环(kp1 ki0.1)以固定转速顶向限位，
 *  指令电流与转速满足阈值持续 100ms 判为堵转，零点=堵转点，再移动到 home。
 *  NOTE: 机械曾建议非拨弹板传动尽量不撞限位，已按用户决定保留堵转找零；
 *  如需改人工零点，将 zero_mode 改为 MECH_AXIS_ZERO_MANUAL。
 *  点动累计小数部分，避免 1ms 周期下小增量被截断为 0。
 *  视觉精瞄(V0.2，DART_VISION_ENABLE=1 时)：先到预设角；每次到位后只用
 *  之后到达的新帧，按 误差x增益 修正目标(单帧、累计均限幅)；连续
 *  YAW_VISION_OK_FRAMES 帧在收敛带内即锁定修正量，供本发及后续各发使用；
 *  丢目标/离线不计数，超时判 FAIL，由单发流程决定降级或中止。
 *  裁判选定目标变化时修正量清零，并递增 epoch 让已就绪的瞄准失效。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "yaw.h"
#include "vision_protocol.h"
#if DART_VISION_ENABLE
#include "judge_protocol.h"
#endif

/* Private macro -------------------------------------------------------------*/
#define YAW_DEG_TO_COUNT(deg)    ((int32_t)((deg) * YAW_COUNT_PER_DEG))

/* Private variables ---------------------------------------------------------*/
static const mech_axis_cfg_t s_yaw_cfg = {
    .motor_id            = DART_MOTOR_YAW,
    .dir_sign            = YAW_DIR_SIGN,
    .out_max             = DART_2006_OUT_MAX,
    .speed_max           = YAW_SPEED_MAX,
    .pos_min             = YAW_DEG_TO_COUNT(YAW_DEG_MIN),
    .pos_max             = YAW_DEG_TO_COUNT(YAW_DEG_MAX),
    .zero_mode           = MECH_AXIS_ZERO_STALL,
    .zero_speed          = YAW_ZERO_SPEED,
    .zero_out_max        = YAW_ZERO_OUT_MAX,
    .zero_spd_kp         = YAW_ZERO_SPD_KP,
    .zero_spd_ki         = YAW_ZERO_SPD_KI,
    .zero_spd_imax       = YAW_ZERO_SPD_IMAX,
    .zero_timeout_ms     = YAW_ZERO_TIMEOUT_MS,
    .home_after_zero     = true,
    .home_pos            = YAW_DEG_TO_COUNT(YAW_DEG_CENTER),
    .arrive_err          = YAW_ARRIVE_ERR,
    .arrive_speed        = YAW_ARRIVE_SPEED,
    .arrive_hold_ms      = YAW_ARRIVE_HOLD_MS,
    .move_timeout_ms     = YAW_MOVE_TIMEOUT_MS,
    .hold_stall_err      = YAW_HOLD_STALL_ERR,
    .jog_lead_max        = YAW_JOG_LEAD_MAX,
    .stall_check_in_move = true,
    .stall_out_min       = YAW_STALL_OUT_MIN,
    .stall_speed_max     = YAW_STALL_SPEED_MAX,
    .stall_hold_ms       = STALL_HOLD_MS,
    .hold_on_fault       = false,
    .pos_kp              = YAW_POS_KP,
    .spd_kp              = YAW_SPD_KP,
    .spd_ki              = YAW_SPD_KI,
    .spd_imax            = YAW_SPD_IMAX,
};

/* 每发目标角 deg，下标 0~3 对应第 1~4 发；上电取配置表或 Flash，屏可改 */
static float s_yaw_shot_deg[DART_SHOT_MAX] = YAW_SHOT_DEG_TABLE;
static float s_yaw_all_deg;     /* 四发整体偏置 deg */

static mech_axis_t s_yaw_axis;
static float s_jog_remainder;   /* 点动未满 1count 的余量 */

/* 视觉精瞄 */
static yaw_aim_e s_aim;             /* 精瞄状态 */
static float     s_vision_trim_deg; /* 已锁定视觉修正 deg */
static uint32_t  s_trim_epoch;      /* 修正失效计数 */
#if DART_VISION_ENABLE
static uint32_t  s_aim_tick;        /* 精瞄开始 ms */
static uint32_t  s_aim_last_cnt;    /* 已处理到的帧计数 */
static uint8_t   s_aim_ok;          /* 连续收敛帧数 */
static bool      s_aim_settled;     /* 本次修正后已到位 */
static int32_t   s_aim_preset;      /* 本发预设角(不含修正) count */
static judge_target_e s_trim_target; /* 修正对应的裁判目标 */
#endif

/* Private functions ---------------------------------------------------------*/
#if DART_VISION_ENABLE
/**
 * @brief  裁判选定目标变化：清零修正量，已就绪的瞄准失效
 */
static void Yaw_Trim_Track_Target(void)
{
    judge_target_e target = Judge_Get_Target();

    /* 离线/无数据时不当作目标变化 */
    if ((target == JUDGE_TARGET_UNKNOWN) || (target == s_trim_target)) {
        return;
    }
    s_trim_target = target;
    s_vision_trim_deg = 0.0f;
    s_trim_epoch++;
}

/**
 * @brief  精瞄周期推进(ControlTask，轴计算之后)
 */
static void Yaw_Aim_Step(uint32_t now)
{
    float err_deg;
    float step_deg;
    float trim_deg;
    uint32_t cnt;
    int32_t target;
    bool ok;

    if (s_aim != YAW_AIM_RUN) {
        return;
    }
    if ((s_yaw_axis.status == MECH_AXIS_FAULT) || (s_yaw_axis.status == MECH_AXIS_DISABLED) ||
        Dart_Time_Elapsed(now, s_aim_tick, YAW_VISION_TIMEOUT_MS)) {
        s_aim = YAW_AIM_FAIL;
        return;
    }
    if (!Mech_Axis_Is_Ready(&s_yaw_axis)) {
        return;
    }
    ok = Vision_Get_Yaw_Error(&err_deg, &cnt);
    if (!s_aim_settled) {
        /* 刚到位：运动中拍到的帧不用 */
        s_aim_settled = true;
        s_aim_last_cnt = cnt;
        return;
    }
    if (cnt == s_aim_last_cnt) {
        return;
    }
    s_aim_last_cnt = cnt;
    if (!ok) {
        s_aim_ok = 0U;      /* 丢目标：等待至超时 */
        return;
    }
    if (Dart_Abs_F(err_deg) <= YAW_VISION_TOL_DEG) {
        s_aim_ok++;
        if (s_aim_ok >= YAW_VISION_OK_FRAMES) {
            s_vision_trim_deg = (float)(s_yaw_axis.target - s_aim_preset) / YAW_COUNT_PER_DEG;
            s_aim = YAW_AIM_DONE;
        }
        return;
    }
    s_aim_ok = 0U;
    step_deg = Dart_Clamp_F(err_deg * YAW_VISION_GAIN, -YAW_VISION_STEP_MAX_DEG, YAW_VISION_STEP_MAX_DEG);
    trim_deg = (float)(s_yaw_axis.target - s_aim_preset) / YAW_COUNT_PER_DEG + step_deg;
    trim_deg = Dart_Clamp_F(trim_deg, -YAW_VISION_TRIM_MAX_DEG, YAW_VISION_TRIM_MAX_DEG);
    target = s_aim_preset + YAW_DEG_TO_COUNT(trim_deg);
    if (!Mech_Axis_Request_Move(&s_yaw_axis, target, 0.0f, now)) {
        s_aim = YAW_AIM_FAIL;
        return;
    }
    s_aim_settled = false;
}
#endif

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  Yaw 初始化
 */
void Yaw_Init(void)
{
    Mech_Axis_Init(&s_yaw_axis, &s_yaw_cfg);
    s_jog_remainder = 0.0f;
    s_aim = YAW_AIM_IDLE;
    s_vision_trim_deg = 0.0f;
    s_trim_epoch = 0U;
#if DART_VISION_ENABLE
    s_aim_tick = 0U;
    s_aim_last_cnt = 0U;
    s_aim_ok = 0U;
    s_aim_settled = false;
    s_aim_preset = 0;
    s_trim_target = JUDGE_TARGET_UNKNOWN;
#endif
}

/**
 * @brief  周期计算
 * @param  now 当前时刻 ms
 */
void Yaw_Step(uint32_t now)
{
    Mech_Axis_Step(&s_yaw_axis, now);
#if DART_VISION_ENABLE
    Yaw_Trim_Track_Target();
    Yaw_Aim_Step(now);
#endif
}

/**
 * @brief  取得 Yaw 轴对象
 */
mech_axis_t *Yaw_Axis(void)
{
    return &s_yaw_axis;
}

/**
 * @brief  请求转到指定角度
 * @param  deg 目标 deg(相对找零基准)
 * @retval false 越限或轴不接受
 */
bool Yaw_Request_Deg(float deg, uint32_t now)
{
    /* 越限由轴对象按 RAM 软限位判断，便于测量时在线放宽 */
    return Mech_Axis_Request_Move(&s_yaw_axis, YAW_DEG_TO_COUNT(deg), 0.0f, now);
}

/**
 * @brief  请求转到第 shot_no 发预设角(含视觉修正)
 * @param  shot_no 发序 1~4
 */
bool Yaw_Request_Shot(uint8_t shot_no, uint32_t now)
{
    if ((shot_no == 0U) || (shot_no > DART_SHOT_MAX)) {
        return false;
    }
    return Yaw_Request_Deg(s_yaw_shot_deg[shot_no - 1U] + s_yaw_all_deg + Yaw_Vision_Trim_Deg(), now);
}

/**
 * @brief  读每发预设角与整体偏置
 * @param  deg     输出：第 1~4 发预设角 deg
 * @param  all_deg 输出：整体偏置 deg
 */
void Yaw_Get_Shot_Table(float deg[DART_SHOT_MAX], float *all_deg)
{
    uint8_t i;

    for (i = 0U; i < DART_SHOT_MAX; i++) {
        deg[i] = s_yaw_shot_deg[i];
    }
    *all_deg = s_yaw_all_deg;
}

/**
 * @brief  检查一组预设角与整体偏置是否都在当前软限位内(不写入)
 * @param  deg     第 1~4 发预设角 deg
 * @param  all_deg 整体偏置 deg
 * @retval false 任一发 预设+偏置 越限
 */
bool Yaw_Check_Shot_Table(const float deg[DART_SHOT_MAX], float all_deg)
{
    uint8_t i;
    int32_t cnt;

    for (i = 0U; i < DART_SHOT_MAX; i++) {
        cnt = YAW_DEG_TO_COUNT(deg[i] + all_deg);
        if ((cnt < s_yaw_axis.pos_min) || (cnt > s_yaw_axis.pos_max)) {
            return false;
        }
    }
    return true;
}

/**
 * @brief  改写每发预设角与整体偏置(RAM；存 Flash 见 dart_param)
 * @param  deg     第 1~4 发预设角 deg
 * @param  all_deg 整体偏置 deg
 * @retval false 任一发 预设+偏置 超出当前软限位，整组不改
 * @note   只改下一次 Yaw_Request_Shot 的目标，不会让轴立即运动；
 *         视觉修正在请求时再叠加，由轴对象做最终越限判断。
 */
bool Yaw_Set_Shot_Table(const float deg[DART_SHOT_MAX], float all_deg)
{
    uint8_t i;

    if (!Yaw_Check_Shot_Table(deg, all_deg)) {
        return false;
    }
    for (i = 0U; i < DART_SHOT_MAX; i++) {
        s_yaw_shot_deg[i] = deg[i];
    }
    s_yaw_all_deg = all_deg;
    return true;
}

/**
 * @brief  点动
 * @param  delta_deg 本周期增量 deg
 */
void Yaw_Jog_Deg(float delta_deg)
{
    float count_f = delta_deg * YAW_COUNT_PER_DEG + s_jog_remainder;
    int32_t count_i = (int32_t)count_f;

    s_jog_remainder = count_f - (float)count_i;
    Mech_Axis_Jog(&s_yaw_axis, count_i);
}

/**
 * @brief  当前角度 deg
 */
float Yaw_Get_Deg(void)
{
    return (float)s_yaw_axis.pos / YAW_COUNT_PER_DEG;
}

/**
 * @brief  Yaw 已到位稳定
 */
bool Yaw_Is_Ready(void)
{
    return Mech_Axis_Is_Ready(&s_yaw_axis);
}

/**
 * @brief  发射时 Yaw 就绪(保持带，比到位判定宽)
 */
bool Yaw_Is_Fire_Ready(void)
{
    return Mech_Axis_Is_Ready_Band(&s_yaw_axis, YAW_FIRE_HOLD_ERR, YAW_FIRE_HOLD_SPEED);
}

/**
 * @brief  已锁定的视觉修正量
 * @retval 修正角 deg；视觉未启用或未收敛过时为 0
 */
float Yaw_Vision_Trim_Deg(void)
{
    return s_vision_trim_deg;
}

/**
 * @brief  本发是否需要视觉精瞄
 * @retval true 视觉已启用，且裁判选定目标在 VISION_TARGET_MASK 内
 *         (无目标信息时按 VISION_UNKNOWN_TARGET_ON)
 */
bool Yaw_Aim_Wanted(void)
{
#if DART_VISION_ENABLE
    judge_target_e target = Judge_Get_Target();

    if (target == JUDGE_TARGET_UNKNOWN) {
        return VISION_UNKNOWN_TARGET_ON != 0;
    }
    return (VISION_TARGET_MASK & (1UL << (uint32_t)target)) != 0U;
#else
    return false;
#endif
}

/**
 * @brief  开始视觉精瞄(须先调用 Yaw_Request_Shot)
 * @param  now 当前时刻 ms
 * @retval false 视觉未启用
 */
bool Yaw_Aim_Start(uint32_t now)
{
#if DART_VISION_ENABLE
    s_aim_preset = s_yaw_axis.target - YAW_DEG_TO_COUNT(s_vision_trim_deg);
    s_aim_tick = now;
    s_aim_ok = 0U;
    s_aim_settled = false;
    s_aim = YAW_AIM_RUN;
    return true;
#else
    (void)now;
    return false;
#endif
}

/**
 * @brief  取消精瞄(轴由调用方保持)
 */
void Yaw_Aim_Cancel(void)
{
    s_aim = YAW_AIM_IDLE;
}

/**
 * @brief  精瞄状态
 */
yaw_aim_e Yaw_Aim_Get(void)
{
    return s_aim;
}

/**
 * @brief  修正失效计数：裁判目标变化时 +1
 * @note   单发流程在瞄准时记下，待发期间变化则重新瞄准
 */
uint32_t Yaw_Aim_Epoch(void)
{
    return s_trim_epoch;
}
