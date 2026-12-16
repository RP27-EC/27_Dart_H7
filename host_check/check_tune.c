/**
 * @file    check_tune.c
 * @brief   上位机纯逻辑检查：dart_tune.c 命令字/点动/往返/参数截断 + mech_axis.c 运动统计
 * @note    电机用一阶惯性 + 积分的简化模型，限位用硬墙模拟；PID 计算与固件 PID.c 相同。
 *          结论只表示"逻辑符合预期"，不代表实机调参效果。
 */
#include <stdio.h>
#include <string.h>
#include "dart_tune.h"
#include "loader.h"
#include "tension.h"
#include "yaw.h"

static int s_fail = 0;
static int s_pass = 0;
#define CHECK(cond, msg) do { if (cond) { s_pass++; } else { s_fail++; \
    printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } } while (0)

/* ---------- 电机模型：稳态转速 = 输出 x gain，时间常数约 20ms ---------- */
typedef struct {
    float raw;        /* 累计 count(浮点积分) */
    float rpm;        /* 转速 rpm */
    float out;        /* 输出 raw */
    float gain;       /* rpm/raw */
    int8_t dir;       /* 与轴 dir_sign 一致 */
    float wall;       /* 逻辑位置硬墙(找零方向) */
} plant_t;

static plant_t s_m[DART_MOTOR_NUM];
static bool s_online = true;

int32_t Dart_Motor_Get_Encoder_Sum(dart_motor_id_e id) { return (int32_t)s_m[id].raw; }
float Dart_Motor_Get_Speed_Rpm(dart_motor_id_e id) { return s_m[id].rpm; }
bool Dart_Motor_Is_Online(dart_motor_id_e id) { (void)id; return s_online; }
bool Dart_Motor_All_Online(void) { return s_online; }
void Dart_Motor_Set_Output(dart_motor_id_e id, float out_raw) { s_m[id].out = out_raw; }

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

static void Plant_Step(plant_t *m)
{
    float logical;

    m->rpm += (m->out * m->gain - m->rpm) * 0.05f;
    m->raw += m->rpm * 8192.0f / 60000.0f;
    logical = (float)m->dir * m->raw;
    if (logical < m->wall) {
        m->raw = (float)m->dir * m->wall;
        m->rpm = 0.0f;
    }
}

/* ---------- 三轴：配置取固件宏，与 loader.c/tension.c/yaw.c 一致的关键项 ---------- */
#define AXIS_CFG(PFX, ID, OUTMAX, SPMAX, HOME) {                                 \
    .motor_id = ID, .dir_sign = PFX##_DIR_SIGN, .out_max = OUTMAX, .speed_max = SPMAX, \
    .pos_min = PFX##_POS_MIN_T, .pos_max = PFX##_POS_MAX_T,                      \
    .zero_mode = MECH_AXIS_ZERO_STALL, .zero_speed = PFX##_ZERO_SPEED,           \
    .zero_out_max = PFX##_ZERO_OUT_MAX, .zero_spd_kp = PFX##_ZERO_SPD_KP,        \
    .zero_spd_ki = PFX##_ZERO_SPD_KI, .zero_spd_imax = PFX##_ZERO_SPD_IMAX,      \
    .zero_timeout_ms = PFX##_ZERO_TIMEOUT_MS, .home_after_zero = true, .home_pos = HOME, \
    .arrive_err = PFX##_ARRIVE_ERR, .arrive_speed = PFX##_ARRIVE_SPEED,          \
    .arrive_hold_ms = PFX##_ARRIVE_HOLD_MS, .move_timeout_ms = PFX##_MOVE_TIMEOUT_MS, \
    .hold_stall_err = PFX##_HOLD_STALL_ERR, .jog_lead_max = PFX##_JOG_LEAD_MAX,  \
    .stall_check_in_move = true, .stall_out_min = PFX##_STALL_OUT_MIN,           \
    .stall_speed_max = PFX##_STALL_SPEED_MAX, .stall_hold_ms = STALL_HOLD_MS,    \
    .hold_on_fault = true, .pos_kp = PFX##_POS_KP, .spd_kp = PFX##_SPD_KP,       \
    .spd_ki = PFX##_SPD_KI, .spd_imax = PFX##_SPD_IMAX, }

#define LOADER_POS_MIN_T   LOADER_POS_MIN
#define LOADER_POS_MAX_T   LOADER_POS_MAX
#define TENSION_POS_MIN_T  TENSION_POS_MIN
#define TENSION_POS_MAX_T  TENSION_POS_MAX
#define YAW_POS_MIN_T      ((int32_t)(YAW_MM_MIN * YAW_CNT_PER_MM))
#define YAW_POS_MAX_T      ((int32_t)(YAW_MM_MAX * YAW_CNT_PER_MM))

static const mech_axis_cfg_t s_cfg_l = AXIS_CFG(LOADER, DART_MOTOR_LOADER_L, DART_3508_OUT_MAX, LOADER_SPEED_FAST, LOADER_POS_UP);
static const mech_axis_cfg_t s_cfg_t = AXIS_CFG(TENSION, DART_MOTOR_TENSION, DART_3508_OUT_MAX, TENSION_SPEED_MAX, 20000);
static const mech_axis_cfg_t s_cfg_y = AXIS_CFG(YAW, DART_MOTOR_YAW, DART_2006_OUT_MAX, YAW_SPEED_MAX, YAW_POS_MIN_T);

static mech_axis_t s_ax_l, s_ax_t, s_ax_y;
mech_axis_t *Loader_Axis(void) { return &s_ax_l; }
mech_axis_t *Tension_Axis(void) { return &s_ax_t; }
mech_axis_t *Yaw_Axis(void) { return &s_ax_y; }

static uint32_t s_now = 1000U;
static bool s_manual = true;
static bool s_loader_safe = true;

static void Run(uint32_t ms)
{
    uint32_t i;
    for (i = 0U; i < ms; i++) {
        s_now++;
        (void)Dart_Tune_Run(s_manual, s_loader_safe, s_now);
        Mech_Axis_Step(&s_ax_l, s_now);
        Mech_Axis_Step(&s_ax_t, s_now);
        Mech_Axis_Step(&s_ax_y, s_now);
        Plant_Step(&s_m[DART_MOTOR_LOADER_L]);
        Plant_Step(&s_m[DART_MOTOR_TENSION]);
        Plant_Step(&s_m[DART_MOTOR_YAW]);
    }
}

static void Cmd(uint8_t axis, uint8_t cmd)
{
    g_dart_tune.axis = axis;
    g_dart_tune.cmd = cmd;
    Run(1U);
}

static void Setup(void)
{
    memset(s_m, 0, sizeof(s_m));
    s_m[DART_MOTOR_LOADER_L] = (plant_t){ 0.0f, 0.0f, 0.0f, 0.5f, LOADER_DIR_SIGN, -20000.0f };
    s_m[DART_MOTOR_TENSION]  = (plant_t){ 0.0f, 0.0f, 0.0f, 0.4f, TENSION_DIR_SIGN, -20000.0f };
    s_m[DART_MOTOR_YAW]      = (plant_t){ 0.0f, 0.0f, 0.0f, 1.0f, YAW_DIR_SIGN, -2000.0f };
    Mech_Axis_Init(&s_ax_l, &s_cfg_l);
    Mech_Axis_Init(&s_ax_t, &s_cfg_t);
    Mech_Axis_Init(&s_ax_y, &s_cfg_y);
    Mech_Axis_Enable(&s_ax_l);
    Mech_Axis_Enable(&s_ax_t);
    Mech_Axis_Enable(&s_ax_y);
    s_manual = true;
    s_loader_safe = true;
    g_dart_tune.enable = 0U;
    g_dart_tune.active = 0U;
    g_dart_tune.job = 0U;
    Run(2U);
}

int main(void)
{
    mech_axis_t *y = &s_ax_y;
    uint32_t guard;

    printf("1. 未找零点动(方向确认/速度阶跃)\n");
    Setup();
    CHECK((g_dart_tune.par_dirty[0] == 0U) && (g_dart_tune.par_dirty[1] == 0U) &&
          (g_dart_tune.par_dirty[2] == 0U) && (g_dart_tune.par_clamped == 0U),
          "上电参数等于宏值：未写回计数为 0，且宏值不被截断");
    g_dart_tune.jog_rpm = 1500.0f;
    g_dart_tune.jog_out_max = 0.0f;
    g_dart_tune.jog_ms = 300U;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_JOG);
    CHECK((g_dart_tune.cmd_ok == 0U) && (g_dart_tune.deny == TUNE_DENY_PARAM) && (g_dart_tune.cmd == 0U),
          "点动限幅 0 应拒绝(防止满电流)");
    g_dart_tune.jog_out_max = 3000.0f;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_JOG);
    CHECK((g_dart_tune.cmd_ok == 1U) && (g_dart_tune.active == 1U) && (y->status == MECH_AXIS_TUNE_SPEED) &&
          !y->zeroed && (y->tune_out_max == 3000.0f), "未找零点动应受理并按限幅运行");
    Run(200U);
    CHECK((y->pos > 0) && (y->stat.spd_rise_ms > 0U) && (y->stat.spd_peak > 1300.0f) &&
          (y->stat.spd_out_peak <= 3000.0f), "点动向逻辑正向，统计上升时间与峰值");
    Run(150U);
    CHECK((g_dart_tune.job == 0U) && (y->status == MECH_AXIS_HOLD), "点动到时长自动保持");

    printf("2. 单轴找零与 GOTO 统计\n");
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_GOTO);
    CHECK(g_dart_tune.deny == TUNE_DENY_NOT_ZEROED, "未找零 GOTO 应拒绝");
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_ZERO);
    CHECK((g_dart_tune.cmd_ok == 1U) && (y->status == MECH_AXIS_ZEROING), "找零命令受理");
    for (guard = 0U; (guard < 20000U) && !((y->status == MECH_AXIS_ARRIVED) && y->zeroed); guard++) {
        Run(1U);
    }
    CHECK(y->zeroed && (y->stat.zero_cnt == 1U) && (y->status == MECH_AXIS_ARRIVED) &&
          (y->target == y->home_pos), "顶墙判零后回 home 到位");
    CHECK((y->stat.move_cnt == 1U) && (y->stat.last_ok == 1U) && (y->stat.last_dist == y->home_pos) &&
          (y->stat.last_ms >= y->stat.last_in_ms) && (y->stat.last_in_ms > 0U), "回 home 计入一次运动统计");
    g_dart_tune.goto_pos = 99999999;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_GOTO);
    CHECK(g_dart_tune.deny == TUNE_DENY_RANGE, "越软限位 GOTO 应拒绝");
    g_dart_tune.goto_pos = y->home_pos + 3000;
    g_dart_tune.move_rpm = 2000.0f;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_GOTO);
    CHECK((y->status == MECH_AXIS_MOVING) && (y->speed_limit == 2000.0f), "GOTO 按 move_rpm 限速");
    Run(3000U);
    CHECK((y->status == MECH_AXIS_ARRIVED) && (y->stat.move_cnt == 2U) && (y->stat.last_dist > 3000 - (int32_t)YAW_ARRIVE_ERR) &&
          (y->stat.last_dist < 3000 + (int32_t)YAW_ARRIVE_ERR) &&
          (y->stat.last_spd_peak > 100.0f) && (y->stat.last_over >= 0), "GOTO 到位并更新 last_*");

    printf("3. 往返与停止\n");
    g_dart_tune.pp_a = y->home_pos;
    g_dart_tune.pp_b = y->home_pos;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_PINGPONG);
    CHECK(g_dart_tune.deny == TUNE_DENY_PARAM, "两端相同应拒绝");
    g_dart_tune.pp_b = y->home_pos + 4000;
    g_dart_tune.pp_dwell_ms = 100U;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_PINGPONG);
    CHECK((g_dart_tune.job == TUNE_CMD_PINGPONG) && (g_dart_tune.pp_to_b == 0U), "往返先去 A");
    Run(8000U);
    CHECK((g_dart_tune.pp_count >= 4U) && (y->stat.move_cnt >= 5U), "往返持续计数单程");
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_STOP);
    CHECK((g_dart_tune.job == 0U) && (y->status == MECH_AXIS_HOLD), "STOP 结束往返原地保持");

    printf("4. 参数截断与下发\n");
    g_dart_tune.par[TUNE_AXIS_YAW].zero_speed = 1000.0f;          /* 配置方向为负 */
    g_dart_tune.par[TUNE_AXIS_YAW].arrive_err = 200.0f;
    g_dart_tune.par[TUNE_AXIS_YAW].pos_kp = -1.0f;
    g_dart_tune.par_clamped = 0U;
    Run(1U);
    CHECK((g_dart_tune.par[TUNE_AXIS_YAW].zero_speed == -1000.0f) && (y->zero_speed == -1000.0f),
          "找零转速方向固定为配置方向");
    CHECK((y->arrive_err == 200.0f) && (y->pos_pid.kp == 0.0f) && (g_dart_tune.par_clamped == 2U),
          "到位误差下发，负 Kp 截断为 0");
    CHECK((g_dart_tune.par_dirty[TUNE_AXIS_YAW] == 3U) && (g_dart_tune.par_dirty[TUNE_AXIS_LOADER] == 0U),
          "改过的 3 个字段计入未写回，其他轴不受影响");
    g_dart_tune.par[TUNE_AXIS_YAW].pos_kp = YAW_POS_KP;
    g_dart_tune.par[TUNE_AXIS_YAW].arrive_err = YAW_ARRIVE_ERR;
    g_dart_tune.par[TUNE_AXIS_YAW].zero_speed = YAW_ZERO_SPEED;
    Run(1U);
    CHECK(g_dart_tune.par_dirty[TUNE_AXIS_YAW] == 0U, "改回宏值后未写回计数归 0");
    g_dart_tune.par[TUNE_AXIS_TENSION].speed_max = 8500.0f;
    Run(1U);
    CHECK((s_ax_t.speed_max == 8500.0f) && (g_dart_tune.par_dirty[TUNE_AXIS_TENSION] == 1U),
          "变力最高转速可在线提到硬上限内");
    g_dart_tune.par[TUNE_AXIS_TENSION].speed_max = TENSION_SPEED_HARD_MAX + 5000.0f;
    g_dart_tune.par[TUNE_AXIS_LOADER].speed_max = LOADER_SPEED_FAST + 1000.0f;
    Run(1U);
    CHECK((s_ax_t.speed_max == TENSION_SPEED_HARD_MAX) && (s_ax_l.speed_max == LOADER_SPEED_HARD_MAX),
          "最高转速超硬上限截断，上膛不能调高");
    g_dart_tune.par[TUNE_AXIS_YAW].speed_max = 3000.0f;
    Run(1U);
    g_dart_tune.goto_pos = y->pos + 2000;
    g_dart_tune.move_rpm = 0.0f;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_GOTO);
    CHECK((y->status == MECH_AXIS_MOVING) && (y->speed_limit == 3000.0f), "默认限速跟随在线最高转速");
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_STOP);
    g_dart_tune.par[TUNE_AXIS_TENSION].speed_max = TENSION_SPEED_MAX;
    g_dart_tune.par[TUNE_AXIS_LOADER].speed_max = LOADER_SPEED_FAST;
    g_dart_tune.par[TUNE_AXIS_YAW].speed_max = YAW_SPEED_MAX;
    Run(1U);
    CHECK((g_dart_tune.par_dirty[TUNE_AXIS_TENSION] == 0U) && (y->speed_max == YAW_SPEED_MAX),
          "最高转速改回宏值");

    printf("5. 卸力与退出\n");
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_RELEASE);
    CHECK((y->status == MECH_AXIS_DISABLED) && y->zeroed, "RELEASE 无输出且保留零点");
    g_dart_tune.goto_pos = y->home_pos;
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_GOTO);
    CHECK(y->status == MECH_AXIS_MOVING, "RELEASE 后 GOTO 自动恢复使能");
    g_dart_tune.enable = 0U;
    Run(1U);
    CHECK((g_dart_tune.active == 0U) && (y->status == MECH_AXIS_HOLD), "写 enable=0 退出，运动中轴原地保持");
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_RELEASE);
    s_manual = false;
    Run(1U);
    CHECK((g_dart_tune.active == 0U) && (y->status == MECH_AXIS_HOLD), "离开手动退出，失能轴恢复保持");
    Cmd(TUNE_AXIS_YAW, TUNE_CMD_STOP);
    CHECK((g_dart_tune.deny == TUNE_DENY_NOT_MANUAL) && (g_dart_tune.cmd == 0U), "非手动命令拒绝");
    Cmd(TUNE_AXIS_NUM, TUNE_CMD_STOP);
    s_manual = true;
    Cmd(TUNE_AXIS_NUM, TUNE_CMD_STOP);
    CHECK(g_dart_tune.deny == TUNE_DENY_AXIS, "非法轴号拒绝");
    Cmd(TUNE_AXIS_YAW, 9U);
    CHECK(g_dart_tune.deny == TUNE_DENY_CMD, "非法命令号拒绝");

    printf("6. 上膛保护\n");
    s_loader_safe = false;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_ZERO);
    CHECK(g_dart_tune.deny == TUNE_DENY_ENERGY, "储能未确认不允许动上膛");
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_STOP);
    CHECK(g_dart_tune.cmd_ok == 1U, "储能未确认仍允许 STOP");
    s_loader_safe = true;
    s_ax_l.zeroed = true;                       /* 直接置零点，省去长时间找零 */
    s_ax_l.zero_ref = Dart_Motor_Get_Encoder_Sum(DART_MOTOR_LOADER_L);
    g_dart_tune.pp_a = LOADER_POS_UP;
    g_dart_tune.pp_b = LOADER_POS_DOWN;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_PINGPONG);
    CHECK(g_dart_tune.deny == TUNE_DENY_RANGE, "上膛往返端点越过 MID 应拒绝");
    g_dart_tune.goto_pos = LOADER_POS_DOWN;
    g_dart_tune.move_rpm = 0.0f;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_GOTO);
    CHECK((s_ax_l.status == MECH_AXIS_MOVING) && (s_ax_l.speed_limit == LOADER_SPEED_SLOW),
          "上膛 GOTO 越过 MID 限速降为慢速");
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_STOP);
    g_dart_tune.move_rpm = 3000.0f;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_GOTO);
    CHECK((s_ax_l.status == MECH_AXIS_MOVING) && (s_ax_l.speed_limit == 3000.0f),
          "越过 MID 时 move_rpm 不超调参上限则按其限速(试提速)");
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_STOP);
    g_dart_tune.move_rpm = LOADER_TUNE_SLOW_MAX + 2000.0f;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_GOTO);
    CHECK((s_ax_l.status == MECH_AXIS_MOVING) && (s_ax_l.speed_limit == LOADER_TUNE_SLOW_MAX),
          "越过 MID 时 move_rpm 超调参上限截到上限");
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_STOP);
    s_ax_l.zero_ref = Dart_Motor_Get_Encoder_Sum(DART_MOTOR_LOADER_L) - (LOADER_POS_MID - 5000);
    Run(1U);
    g_dart_tune.jog_rpm = 600.0f;
    g_dart_tune.jog_ms = 5000U;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_JOG);
    Run(1500U);
    CHECK((g_dart_tune.job == 0U) && (s_ax_l.status == MECH_AXIS_HOLD) && (s_ax_l.pos < LOADER_POS_MID + 3000),
          "已找零上膛向下点动越过 MID 即停");
    /* 上膛 RELEASE：越过 MID 或未找零拒绝，空行程内允许 */
    s_ax_l.zero_ref = Dart_Motor_Get_Encoder_Sum(DART_MOTOR_LOADER_L) - (LOADER_POS_MID + 20000);
    Run(1U);
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_STOP);
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_RELEASE);
    CHECK((g_dart_tune.deny == TUNE_DENY_LOADED) && (s_ax_l.status != MECH_AXIS_DISABLED),
          "上膛越过 MID 拒绝 RELEASE(防滑台空放)");
    s_ax_l.zeroed = false;
    s_ax_l.zero_ref = Dart_Motor_Get_Encoder_Sum(DART_MOTOR_LOADER_L) - LOADER_POS_UP;
    Run(1U);
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_RELEASE);
    CHECK((g_dart_tune.deny == TUNE_DENY_LOADED) && (s_ax_l.status != MECH_AXIS_DISABLED),
          "上膛未找零位置不可信，拒绝 RELEASE");
    s_ax_l.zeroed = true;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_STOP);
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_RELEASE);
    CHECK((g_dart_tune.cmd_ok == 1U) && (s_ax_l.status == MECH_AXIS_DISABLED),
          "上膛在 UP(空行程)允许 RELEASE");
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_STOP);
    g_dart_tune.jog_rpm = -600.0f;
    Cmd(TUNE_AXIS_LOADER, TUNE_CMD_JOG);
    CHECK(g_dart_tune.job == TUNE_CMD_JOG, "向上点动允许");
    s_loader_safe = false;
    Run(1U);
    CHECK((g_dart_tune.job == 0U) && (s_ax_l.status == MECH_AXIS_HOLD), "储能状态变化时上膛任务立即停");

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
