/**
 * host_check：Yaw 丝杠 mm 换算、找零方向与时限、旧 Flash 参数(V4 角度)迁移。
 * 用真实 yaw.c / mech_axis.c / dart_param.c，电机为一阶模型；不代表实机通过。
 */
#include <stdio.h>
#include <string.h>
#include "yaw.h"
#include "tension.h"
#include "loadcell.h"
#include "dart_param.h"
#include "param_record.h"
#include "drv_flash.h"
#include "dart_motor.h"
#include "dart_app.h"
#include "tf_log.h"

#define STROKE_CNT  (6606101.0f)   /* 2026-12-16 手转两端 count，取较短一次 */

static int s_ok;
static int s_fail;
#define CHECK(c, m) do { if (c) { s_ok++; } else { s_fail++; printf("  [FAIL] %s (line %d)\n", m, __LINE__); } } while (0)

/* 与 dart_param.c 中 V4/V5 载荷布局一致 */
typedef struct {
    loadcell_param_t lc;
    force_cfg_t      force;
    uint32_t         shot_total;
    float            yaw[DART_SHOT_MAX];
    float            yaw_all;
    int32_t          ten[DART_SHOT_MAX];
    int32_t          ten_all;
} payload_t;

/* ---------- 桩 ---------- */
uint8_t g_flash[DRV_FLASH_PARAM_SIZE];
static uint32_t s_now;
static double s_raw;      /* 编码器累计；0 = 最左，往右为正(实测方向) */
static float s_rpm;
static float s_out;
static bool s_online = true;
static int32_t s_ten[DART_SHOT_MAX];
static int32_t s_ten_all;
static uint32_t s_lc_apply;

uint32_t HAL_GetTick(void) { return s_now; }
HAL_StatusTypeDef Drv_Flash_Erase_Param(void) { return HAL_OK; }
HAL_StatusTypeDef Drv_Flash_Program(uint32_t a, const uint8_t *d, uint32_t n) { (void)a; (void)d; (void)n; return HAL_OK; }
void Dart_Wdg_Long_Begin(void) { }
void Dart_Wdg_Long_End(void) { }
bool Log_Write(log_level_e l, const char *f, int n, const char *fmt, ...) { (void)l; (void)f; (void)n; (void)fmt; return true; }
void Loadcell_Get_Param(loadcell_param_t *p) { memset(p, 0, sizeof(*p)); }
void Loadcell_Apply_Param(const loadcell_param_t *p) { (void)p; s_lc_apply++; }
void Tension_Get_Force_Cfg(force_cfg_t *c) { memset(c, 0, sizeof(*c)); }
void Tension_Apply_Force_Cfg(const force_cfg_t *c) { (void)c; }
void Tension_Get_Shot_Table(int32_t pos[DART_SHOT_MAX], int32_t *all) { memcpy(pos, s_ten, sizeof(s_ten)); *all = s_ten_all; }
bool Tension_Check_Shot_Table(const int32_t pos[DART_SHOT_MAX], int32_t all) { (void)pos; (void)all; return true; }
bool Tension_Set_Shot_Table(const int32_t pos[DART_SHOT_MAX], int32_t all) { memcpy(s_ten, pos, sizeof(s_ten)); s_ten_all = all; return true; }

int32_t Dart_Motor_Get_Encoder_Sum(dart_motor_id_e id) { (void)id; return (int32_t)s_raw; }
float Dart_Motor_Get_Speed_Rpm(dart_motor_id_e id) { (void)id; return s_rpm; }
bool Dart_Motor_Is_Online(dart_motor_id_e id) { (void)id; return s_online; }
bool Dart_Motor_All_Online(void) { return true; }
void Dart_Motor_Set_Output(dart_motor_id_e id, float out) { (void)id; s_out = out; }

void single_pid_ctrl(pid_ctrl_t *p)
{
    p->integral += p->err;
    if (p->integral > p->integral_max) p->integral = p->integral_max;
    if (p->integral < -p->integral_max) p->integral = -p->integral_max;
    p->out = p->kp * p->err + p->ki * p->integral;
    if (p->out > p->out_max) p->out = p->out_max;
    if (p->out < -p->out_max) p->out = -p->out_max;
}

static void Run(uint32_t ms)
{
    while (ms-- != 0U) {
        s_now++;
        Yaw_Step(s_now);
        s_rpm += (s_out * 2.0f - s_rpm) * 0.05f;
        s_raw += (double)s_rpm * 8192.0 / 60000.0;
        if (s_raw < 0.0) { s_raw = 0.0; s_rpm = 0.0f; }
        if (s_raw > STROKE_CNT) { s_raw = STROKE_CNT; s_rpm = 0.0f; }
    }
}

static uint32_t Wait_Arrived(uint32_t max_ms)
{
    uint32_t t = 0U;
    while ((t < max_ms) && (Yaw_Axis()->status != MECH_AXIS_ARRIVED) && (Yaw_Axis()->status != MECH_AXIS_FAULT)) {
        Run(1U);
        t++;
    }
    return t;
}

static void Flash_Put(uint16_t ver, const payload_t *p)
{
    memset(g_flash, 0xFF, sizeof(g_flash));
    Param_Slot_Seal(g_flash, ver, 7U, p, (uint16_t)sizeof(*p));
}

int main(void)
{
    mech_axis_t *y = Yaw_Axis();
    float mm[DART_SHOT_MAX];
    float all;
    payload_t old;
    uint32_t t;
    uint32_t i;

    printf("1. 从最左找零：往右撞限位，时限够\n");
    s_raw = 0.0;
    Yaw_Init();
    Mech_Axis_Enable(y);
    Run(1U);
    CHECK(Mech_Axis_Request_Zero(y, s_now), "找零受理");
    Run(1000U);
    CHECK(s_raw > 0.0, "找零应往右走");
    t = 0U;
    while (!y->zeroed && (y->status != MECH_AXIS_FAULT) && (t < 60000U)) { Run(1U); t++; }
    CHECK(y->zeroed && (s_raw > STROKE_CNT - 2.0), "零点在最右");
    printf("   最左到最右找零约 %lu ms\n", (unsigned long)(t + 1000U));
    (void)Wait_Arrived(30000U);
    CHECK((y->status == MECH_AXIS_ARRIVED) && (Dart_Abs_F(Yaw_Get_Mm() - YAW_ZERO_BACKOFF_MM) < 0.05f), "找零后回退 5 mm 停住");
    CHECK(y->pos_max < (int32_t)STROKE_CNT, "左软限位在硬限位以内");

    printf("2. mm 换算与限位\n");
    CHECK(Yaw_Request_Mm(50.0f, s_now) && (y->target == 3686400), "50 mm = 3686400 count");
    (void)Wait_Arrived(30000U);
    CHECK(Dart_Abs_F((float)((STROKE_CNT - s_raw) / 73728.0) - 50.0f) < 0.05f, "往左为正，走到 50 mm");
    CHECK(!Yaw_Request_Mm(1.0f, s_now) && !Yaw_Request_Mm(90.0f, s_now), "越软限位拒绝");
    Run(1U);
    for (i = 0U; i < 500U; i++) { Yaw_Jog_Mm(-YAW_JOG_MM_PER_MS); Run(1U); }
    Run(500U);
    CHECK((y->status == MECH_AXIS_HOLD) && (Dart_Abs_F(Yaw_Get_Mm() - 57.25f) < 0.2f), "满杆 0.5 s 约走 7.25 mm，不误报堵转");

    printf("3. 预设表\n");
    i = (uint32_t)y->target;
    CHECK(!Yaw_Request_Preset(1U, s_now) && (y->target == (int32_t)i), "预设表没设置过，找零后不自动去");
    mm[0] = 20.0f; mm[1] = 30.0f; mm[2] = 40.0f; mm[3] = 86.0f;
    CHECK(!Yaw_Set_Shot_Table(mm, 2.0f), "任一发越限整组不改");
    CHECK(Yaw_Set_Shot_Table(mm, 0.5f) && Yaw_Request_Shot(2U, s_now) && (y->target == (int32_t)(30.5f * YAW_CNT_PER_MM)),
          "目标 = 单发 + 整体偏置");
    CHECK(Yaw_Request_Preset(1U, s_now) && (y->target == (int32_t)(20.5f * YAW_CNT_PER_MM)) && !Yaw_Request_Preset(5U, s_now),
          "设置过后可去预设，发序非法拒绝");
    (void)Yaw_Request_Shot(2U, s_now);

    printf("3b. 记位\n");
    (void)Wait_Arrived(30000U);
    CHECK((Yaw_Teach_Shot(2U) == YAW_TEACH_OK) && Yaw_Request_Shot(2U, s_now) &&
          (Dart_Abs_F((float)(y->target - y->pos)) <= 8.0f), "记位扣整体偏置，去该发仍是当前位置");
    Yaw_Get_Shot_Table(mm, &all);
    CHECK((mm[0] == 20.0f) && (Dart_Abs_F(mm[1] - 30.0f) < 0.02f) && (mm[3] == 86.0f) && (all == 0.5f), "只改选中的一发");
    (void)Wait_Arrived(30000U);
    CHECK(Yaw_Teach_Shot(0U) == YAW_TEACH_OK, "四发都记");
    Yaw_Get_Shot_Table(mm, &all);
    CHECK((mm[0] == mm[3]) && (Dart_Abs_F(mm[0] - 30.0f) < 0.02f), "四发相同");
    CHECK(Yaw_Teach_Shot(5U) == YAW_TEACH_RANGE, "发序非法拒绝");
    for (i = 0U; i < 200U; i++) { Yaw_Jog_Mm(-YAW_JOG_MM_PER_MS); Run(1U); }
    CHECK((y->status == MECH_AXIS_HOLD) && (Yaw_Teach_Shot(0U) == YAW_TEACH_MOVING), "摇杆推动中拒绝");
    Run(2000U);
    s_online = false;
    CHECK(Yaw_Teach_Shot(0U) == YAW_TEACH_OFFLINE, "离线拒绝");
    s_online = true;
    y->zeroed = false;
    CHECK(Yaw_Teach_Shot(0U) == YAW_TEACH_NOT_ZEROED, "未找零拒绝");
    y->zeroed = true;
    Mech_Axis_Disable(y);
    CHECK(Yaw_Teach_Shot(0U) == YAW_TEACH_OK, "安全档失能时可记");
    Yaw_Get_Shot_Table(mm, &all);
    CHECK((mm[0] == mm[3]) && (mm[0] > 31.0f), "被拒期间没改，失能时记的是新位置");

    printf("4. Flash 旧记录(V4，Yaw 为角度)\n");
    memset(&old, 0, sizeof(old));
    old.shot_total = 12U;
    for (i = 0U; i < DART_SHOT_MAX; i++) { old.yaw[i] = 15.8f; old.ten[i] = 1769092 + (int32_t)i; }
    old.yaw_all = 1.0f;
    old.ten_all = 55;
    Flash_Put(4U, &old);
    Yaw_Init();
    for (i = 0U; i < DART_SHOT_MAX; i++) { mm[i] = YAW_MM_CENTER; }
    (void)Yaw_Set_Shot_Table(mm, 0.0f);
    Dart_Param_Init();
    Yaw_Get_Shot_Table(mm, &all);
    CHECK((g_dart_param.load_result == DART_PARAM_RES_OLD_OK) && (g_dart_param.preset_load == 1U), "V4 可载入");
    CHECK((s_ten[0] == 1769092) && (s_ten[3] == 1769095) && (s_ten_all == 55), "变力记忆点保留");
    CHECK((g_shot_total.total == 12U) && (s_lc_apply == 1U), "计数与测力标定保留");
    CHECK((mm[0] == YAW_MM_CENTER) && (mm[3] == YAW_MM_CENTER) && (all == 0.0f), "旧角度不当成 mm 用");

    printf("5. Flash 新记录(V5，mm)\n");
    old.yaw[0] = 33.3f;
    Flash_Put(5U, &old);
    Dart_Param_Init();
    Yaw_Get_Shot_Table(mm, &all);
    CHECK((g_dart_param.load_result == DART_PARAM_RES_OK) && (mm[0] == 33.3f) && (all == 1.0f), "V5 原样载入");

    printf("结果：通过 %d，失败 %d\n", s_ok, s_fail);
    return (s_fail != 0) ? 1 : 0;
}
