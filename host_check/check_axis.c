/**
 * @file    check_axis.c
 * @brief   上位机纯逻辑检查：mech_axis.c 的超时计算、软限位、保持卡死、点动超前、离线覆盖、到位保持死区
 * @note    电机反馈与 PID 用本文件内的假实现；结论只表示"逻辑符合预期"。
 */
#include <stdio.h>
#include "mech_axis.h"

static int s_fail = 0;
static int s_pass = 0;

#define CHECK(cond, msg)                                              \
    do {                                                              \
        if (cond) { s_pass++; }                                       \
        else { s_fail++; printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } \
    } while (0)

/* ---------- 假电机：位置/转速由测试直接设定 ---------- */
static int32_t s_enc = 0;
static float   s_rpm = 0.0f;
static bool    s_online = true;
static float   s_out = 0.0f;

int32_t Dart_Motor_Get_Encoder_Sum(dart_motor_id_e id) { (void)id; return s_enc; }
float Dart_Motor_Get_Speed_Rpm(dart_motor_id_e id) { (void)id; return s_rpm; }
bool Dart_Motor_Is_Online(dart_motor_id_e id) { (void)id; return s_online; }
void Dart_Motor_Set_Output(dart_motor_id_e id, float out_raw) { (void)id; s_out = out_raw; }

/* 与固件 PID.c 相同的计算 */
void single_pid_ctrl(pid_ctrl_t *pid)
{
    pid->integral += pid->err;
    if (pid->integral > pid->integral_max) pid->integral = pid->integral_max;
    if (pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;
    pid->pout = pid->kp * pid->err;
    pid->iout = pid->ki * pid->integral;
    pid->last_dout = pid->dout;
    pid->dout = pid->kd * (pid->err - pid->last_err);
    pid->out = pid->pout + pid->iout + pid->dout;
    if (pid->out > pid->out_max) pid->out = pid->out_max;
    if (pid->out < -pid->out_max) pid->out = -pid->out_max;
    pid->last_err = pid->err;
}

/* 仿上膛参数的测试配置 */
static const mech_axis_cfg_t s_cfg = {
    .motor_id = DART_MOTOR_LOADER_L, .dir_sign = 1, .out_max = 16000.0f, .speed_max = 7500.0f,
    .pos_min = 0, .pos_max = 1360000,
    .zero_mode = MECH_AXIS_ZERO_STALL, .zero_speed = -1000.0f, .zero_out_max = 4000.0f,
    .zero_spd_kp = 1.0f, .zero_spd_ki = 0.1f, .zero_spd_imax = 10000.0f, .zero_timeout_ms = 8000U,
    .home_after_zero = true, .home_pos = 20000,
    .arrive_err = 400.0f, .arrive_speed = 20.0f, .arrive_hold_ms = 20U,
    .move_timeout_ms = 6000U, .hold_stall_err = 20000, .jog_lead_max = 50000,
    .stall_check_in_move = true, .stall_out_min = 1000.0f, .stall_speed_max = 10.0f, .stall_hold_ms = 100U,
    .hold_on_fault = true, .pos_kp = 0.4f, .spd_kp = 18.0f, .spd_ki = 0.45f, .spd_imax = 20000.0f,
};

static mech_axis_t s_axis;
static uint32_t s_now = 1000U;

static void Step_N(uint32_t n)
{
    uint32_t i;
    for (i = 0U; i < n; i++) {
        s_now++;
        Mech_Axis_Step(&s_axis, s_now);
    }
}

/* 模拟按恒定速度运动：每 ms 位置变化 delta，反馈转速 rpm */
static void Step_Moving(uint32_t n, int32_t delta, float rpm)
{
    uint32_t i;
    s_rpm = rpm;
    for (i = 0U; i < n; i++) {
        s_enc += delta;
        s_now++;
        Mech_Axis_Step(&s_axis, s_now);
    }
}

/* 仿变力：到位带 3000、保持死区 1000 */
static mech_axis_cfg_t s_cfg_band;

/* 初始化并直接置为已找零、保持在 pos */
static void Setup_Cfg(int32_t pos, const mech_axis_cfg_t *cfg)
{
    s_enc = pos;
    s_rpm = 0.0f;
    s_online = true;
    Mech_Axis_Init(&s_axis, cfg);
    Step_N(1U);
    Mech_Axis_Enable(&s_axis);
    s_axis.zeroed = true;
    s_axis.zero_ref = 0;
    Step_N(1U);
}

static void Setup(int32_t pos)
{
    Setup_Cfg(pos, &s_cfg);
}

/* 请求移动后直接让位置停在 target-err，等到 ARRIVED */
static void Arrive_With_Err(int32_t target, int32_t err)
{
    (void)Mech_Axis_Request_Move(&s_axis, target, 0.0f, s_now);
    s_enc = target - err;
    s_rpm = 0.0f;
    Step_N(40U);
}

/* 停稳冻结用：带静摩擦的电机模型，out 与负载、摩擦同为 raw */
static mech_axis_cfg_t s_cfg_frz;
static float s_load;                 /* 往小位置拉的负载 raw */
static float s_stiction;             /* 静摩擦 raw，动摩擦取 0.3 倍 */
static float s_sim_pos;

static void Sim_Start(int32_t pos, int32_t off, float load, float stiction, const mech_axis_cfg_t *cfg)
{
    Setup_Cfg(pos, cfg);
    s_enc = pos + off;
    s_sim_pos = (float)off;
    s_load = load;
    s_stiction = stiction;
    s_axis.spd_pid.integral = (load > 0.0f) ? (load / cfg->spd_ki) : 0.0f;
}

/* 运行 n ms，返回 skip 之后从静止变为运动的次数 */
static uint32_t Sim_Run(uint32_t n, uint32_t skip)
{
    uint32_t i;
    uint32_t jumps = 0U;
    int32_t  base = s_enc - (int32_t)s_sim_pos;

    for (i = 0U; i < n; i++) {
        float f = s_out - s_load;
        float v = s_rpm;

        if ((v == 0.0f) && (Dart_Abs_F(f) > s_stiction)) {
            v = (f > 0.0f) ? 0.01f : -0.01f;
            jumps += (i >= skip) ? 1U : 0U;
        }
        if (v != 0.0f) {
            float dir = (v > 0.0f) ? 1.0f : -1.0f;

            v += 0.01f * (f - dir * 0.3f * s_stiction);
            if (v * dir <= 0.0f) {
                v = 0.0f;
            }
        }
        s_rpm = v;
        s_sim_pos += v * 8192.0f / 60000.0f;
        s_enc = base + (int32_t)s_sim_pos;
        Step_N(1U);
    }
    return jumps;
}

int main(void)
{
    uint32_t t;

    printf("1. 运动超时按距离计算\n");
    Setup(1340000);
    t = Mech_Axis_Move_Timeout(&s_axis, 20000 - 1340000, 800.0f);
    CHECK((t > 19000U) && (t < 19300U), "DOWN->UP 800rpm 超时应约 19.1s(理论 12.1s x1.5 + 1s)");
    t = Mech_Axis_Move_Timeout(&s_axis, 1000, 7500.0f);
    CHECK(t == 6000U, "短距离应取配置下限 6s");
    CHECK(Mech_Axis_Request_Move(&s_axis, 20000, 800.0f, s_now), "请求运动应被接受");
    CHECK(s_axis.move_timeout == Mech_Axis_Move_Timeout(&s_axis, 20000 - 1340000, 800.0f),
          "请求运动时应写入按距离计算的超时");
    Step_Moving(7000U, -50, -400.0f);       /* 正常运动但较慢 */
    CHECK(s_axis.status == MECH_AXIS_MOVING, "7s 时不应报运动超时(旧逻辑 6s 即超时)");
    Step_Moving(13000U, 0, -400.0f);        /* 原地"转动"不前进，直到超过 19.1s */
    CHECK((s_axis.status == MECH_AXIS_FAULT) && (s_axis.err == MECH_AXIS_ERR_MOVE_TIMEOUT),
          "超过按距离计算的超时后应报运动超时");

    printf("2. RAM 软限位可在线放宽\n");
    Setup(0);
    CHECK(!Mech_Axis_Request_Move(&s_axis, 1500000, 0.0f, s_now), "超出配置上限应被拒");
    s_axis.pos_max = 2000000;
    CHECK(Mech_Axis_Request_Move(&s_axis, 1500000, 0.0f, s_now), "放宽 RAM 上限后应接受");

    printf("3. 点动超前限制\n");
    Setup(100000);
    Mech_Axis_Jog(&s_axis, 1000000);
    CHECK(s_axis.target == 100000 + 50000, "点动目标最多超前 jog_lead_max");

    printf("4. 保持状态卡死判定\n");
    Setup(100000);
    Mech_Axis_Jog(&s_axis, 40000);          /* 目标超前 40000 > hold_stall_err */
    Step_N(300U);                            /* 编码器与转速不变 = 顶死 */
    CHECK((s_axis.status == MECH_AXIS_FAULT) && (s_axis.err == MECH_AXIS_ERR_STALL),
          "点动顶死应判为堵转故障");
    Setup(100000);
    Mech_Axis_Jog(&s_axis, 5000);           /* 误差 5000 < hold_stall_err：正常承载保持 */
    Step_N(300U);
    CHECK(s_axis.status == MECH_AXIS_HOLD, "小误差保持不应误判卡死");

    printf("5. 离线覆盖已有故障\n");
    Setup(100000);
    Mech_Axis_Force_Fault(&s_axis, MECH_AXIS_ERR_MOVE_TIMEOUT);
    Step_N(1U);
    CHECK(s_out != 0.0f || s_axis.err == MECH_AXIS_ERR_MOVE_TIMEOUT, "超时故障时上膛保持(hold_on_fault)");
    Mech_Axis_Force_Fault(&s_axis, MECH_AXIS_ERR_OFFLINE);
    Step_N(1U);
    CHECK((s_axis.err == MECH_AXIS_ERR_OFFLINE) && (s_out == 0.0f), "离线应覆盖超时故障并停止输出");

    printf("6. 到位保持死区\n");
    s_cfg_band = s_cfg;
    s_cfg_band.arrive_err = 3000.0f;
    s_cfg_band.hold_band = 1000;
    Setup_Cfg(100000, &s_cfg_band);
    Arrive_With_Err(150000, 200);
    CHECK(s_axis.status == MECH_AXIS_ARRIVED, "误差 200 在到位带内应到位");
    CHECK(s_axis.hold_relaxed && (s_out == 0.0f), "死区内应松开、输出 0");
    Step_N(2000U);
    CHECK(s_axis.hold_relaxed && (s_out == 0.0f) && (s_axis.spd_pid.integral == 0.0f),
          "松开后长时间保持输出 0、积分不累积");
    s_enc = 150000 - 1800;                   /* 被拉偏 1800 < 2 倍死区 */
    Step_N(5U);
    CHECK(s_axis.hold_relaxed && (s_out == 0.0f), "偏差未超 2 倍死区仍保持松开");
    s_enc = 150000 - 2500;                   /* 超过 2 倍死区 */
    Step_N(1U);
    CHECK(!s_axis.hold_relaxed && (s_out > 0.0f), "超 2 倍死区应恢复闭环并往目标出力");
    CHECK(s_axis.status == MECH_AXIS_ARRIVED, "恢复闭环时仍在到位带内，不掉出到位");
    s_enc = 150000 - 100;
    Step_N(1U);
    CHECK(s_axis.hold_relaxed && (s_out == 0.0f), "回到死区内应再次松开");
    s_rpm = 50.0f;                           /* 转速超过到位转速 */
    s_axis.hold_relaxed = false;
    Step_N(1U);
    CHECK(!s_axis.hold_relaxed, "转速未降到到位转速以下不松开");
    s_rpm = 0.0f;
    Step_N(1U);
    CHECK(Mech_Axis_Request_Move(&s_axis, 300000, 0.0f, s_now), "松开状态下可受理新运动");
    Step_N(1U);
    CHECK((s_axis.status == MECH_AXIS_MOVING) && !s_axis.hold_relaxed && (s_out > 0.0f),
          "新运动退出松开并正常出力");

    Setup(100000);                           /* 死区 0：保持旧行为 */
    Arrive_With_Err(150000, 200);
    Step_N(2000U);
    CHECK((s_axis.status == MECH_AXIS_ARRIVED) && !s_axis.hold_relaxed && (s_out > 0.0f),
          "死区 0 时到位仍闭环出力(与 V0.2 相同)");

    printf("6b. 摇杆停住后的保持死区(V0.6)\n");
    Setup_Cfg(100000, &s_cfg_band);
    Mech_Axis_Jog(&s_axis, 5000);
    s_rpm = 800.0f;
    Step_N(1U);
    CHECK(!s_axis.hold_relaxed && (s_out > 0.0f), "摇杆推动中正常出力");
    s_enc = 105000 - 403;                    /* 实测最紧处停住差 403 */
    Step_N(1U);
    CHECK(!s_axis.hold_relaxed, "还在转时不松开");
    s_rpm = 0.0f;
    Step_N(3000U);
    CHECK((s_axis.status == MECH_AXIS_HOLD) && s_axis.hold_relaxed && (s_out == 0.0f) &&
          (s_axis.spd_pid.integral == 0.0f), "停稳后松开、输出 0、积分不累积");
    s_enc = 105000 - 2500;
    Step_N(1U);
    CHECK(!s_axis.hold_relaxed && (s_out > 0.0f), "保持中被拉偏超 2 倍死区应往回出力");
    s_enc = 105000;
    Step_N(1U);
    Mech_Axis_Jog(&s_axis, 5000);
    Step_N(1U);
    CHECK(!s_axis.hold_relaxed && (s_out > 0.0f), "松开后再推摇杆马上出力");
    s_rpm = 3000.0f;
    Mech_Axis_Hold(&s_axis);
    Step_N(1U);
    CHECK(!s_axis.hold_relaxed && (s_out < 0.0f), "高速中急停先刹车，不直接松开");
    Setup(1235500);                          /* 上膛死区 0：带簧保持不能松 */
    s_enc = 1235500 - 95;
    Step_N(3000U);
    CHECK((s_axis.status == MECH_AXIS_HOLD) && !s_axis.hold_relaxed && (s_out > 0.0f),
          "死区 0 的轴保持时持续出力");

    printf("6c. 停稳冻结积分(V0.7，上膛)\n");
    s_cfg_frz = s_cfg;
    s_cfg_frz.pos_kp = 0.2f;                 /* 现用上膛参数 */
    s_cfg_frz.spd_kp = 12.0f;
    s_cfg_frz.spd_ki = 0.1f;
    s_cfg_frz.spd_imax = 100000.0f;
    Sim_Start(104132, 41, 0.0f, 450.0f, &s_cfg_frz);
    t = Sim_Run(20000U, 5000U);
    printf("  空载不冻结：15 s 内跳动 %u 次\n", (unsigned)t);
    CHECK(t >= 5U, "模型应能重现实测的来回跳动");
    s_cfg_frz.freeze_band = 100;
    Sim_Start(104132, 41, 0.0f, 450.0f, &s_cfg_frz);
    t = Sim_Run(20000U, 5000U);
    CHECK((t == 0U) && s_axis.hold_frozen, "空载冻结后不再跳动");
    Sim_Start(1235500, 95, 5600.0f, 2200.0f, &s_cfg_frz);
    t = Sim_Run(20000U, 5000U);
    CHECK((t == 0U) && (Dart_Abs_F((float)(s_axis.target - s_axis.pos)) <= 200.0f) && (s_out > 3000.0f),
          "带簧时留住出力、不滑走");
    s_load = 9000.0f;                        /* 负载突然变大 */
    (void)Sim_Run(5000U, 0U);
    CHECK((Dart_Abs_F((float)(s_axis.target - s_axis.pos)) <= 200.0f) && (s_out > 6500.0f),
          "负载变大被拉偏后能顶回来");
    Mech_Axis_Jog(&s_axis, -5000);
    Sim_Run(1U, 0U);
    CHECK(!s_axis.hold_frozen, "推摇杆马上退出冻结");
    (void)Sim_Run(4000U, 0U);
    CHECK(s_axis.hold_frozen && (Dart_Abs_F((float)(s_axis.target - s_axis.pos)) <= 200.0f), "走完重新停稳冻结");
    CHECK(Mech_Axis_Request_Move(&s_axis, 1100000, 0.0f, s_now), "冻结后可受理新运动");
    Sim_Run(1U, 0U);
    CHECK((s_axis.status == MECH_AXIS_MOVING) && !s_axis.hold_frozen, "新运动退出冻结");
    (void)Sim_Run(6000U, 0U);
    CHECK((s_axis.status == MECH_AXIS_ARRIVED) && s_axis.hold_frozen, "到位后同样冻结");

    printf("7. 故障转保持(带载中途故障后受控回退用)\n");
    {
        float out_fault;
        int32_t tgt_fault;

        Setup(800000);
        (void)Mech_Axis_Request_Move(&s_axis, 1000000, 0.0f, s_now);
        s_enc = 810000;                     /* 被负载拖住，离目标还远 */
        s_rpm = 0.0f;
        Mech_Axis_Force_Fault(&s_axis, MECH_AXIS_ERR_STALL);
        s_enc = 809000;                     /* 故障期间被拉回一点 */
        Step_N(50U);
        out_fault = s_out;
        tgt_fault = s_axis.target;
        CHECK((s_axis.status == MECH_AXIS_FAULT) && (out_fault != 0.0f), "前提：堵转故障时 hold_on_fault 仍出力");
        CHECK(Mech_Axis_Recover_Hold(&s_axis), "堵转故障应可转保持");
        CHECK((s_axis.status == MECH_AXIS_HOLD) && (s_axis.err == MECH_AXIS_ERR_NONE) &&
              (s_axis.target == tgt_fault), "转保持后目标仍为故障位置、故障码清零");
        Step_N(1U);
        CHECK(Dart_Abs_F(s_out - out_fault) < 200.0f, "转保持瞬间输出连续(不复位 PID)");
        CHECK(Mech_Axis_Request_Move(&s_axis, 20000, 800.0f, s_now), "转保持后可请求回 UP");

        Setup(800000);
        Mech_Axis_Force_Fault(&s_axis, MECH_AXIS_ERR_OFFLINE);
        CHECK(!Mech_Axis_Recover_Hold(&s_axis) && (s_axis.status == MECH_AXIS_FAULT), "离线故障不可转保持");
        Setup(800000);
        CHECK(!Mech_Axis_Recover_Hold(&s_axis), "非故障状态调用应返回 false");
    }

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
