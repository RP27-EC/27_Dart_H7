/**
 * @file    check_force_ctrl.c
 * @brief   上位机纯逻辑检查：force_ctrl.c 力闭环状态机
 * @note    用线性假机构 F = F_base + k*(trim) 模拟丝杆预紧；轴"到位"由测试直接给出。
 *          可注入若干个样本的尖峰，检查去极值均值与出带确认(V1.1)。
 *          结论只表示"逻辑符合预期"，不代表功能或实机验证。
 */
#include <stdio.h>
#include "force_ctrl.h"

static int s_fail = 0;
static int s_pass = 0;
#define CHECK(cond, msg) do { if (cond) { s_pass++; } else { s_fail++; \
    printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } } while (0)

static force_param_t Default_Param(void)
{
    force_param_t p;
    p.tol_n = 2.0f;
    p.hold_drift_n = 4.0f;
    p.kp_cnt_per_n = 100.0f;
    p.step_max_cnt = 2000;
    p.trim_max_cnt = 20000;
    p.backoff_cnt = 300;
    p.backoff_max = 2U;
    p.relock_max = 1U;
    p.dir_sign = 1;
    p.avg_num = 0U;                      /* 0 = 默认 6 个样本 */
    p.settle_ms = 100U;
    p.move_settle_ms = 50U;
    p.adjust_timeout_ms = 10000U;
    p.hold_max_ms = 5000U;
    p.fresh_ms = 100U;
    return p;
}

/* 仿真环境 */
static uint32_t s_now;
static uint32_t s_seq;
static float    s_force_per_cnt;  /* 假机构 N/count */
static float    s_force_base;     /* trim=0 时的力 N */
static int32_t  s_cmd_trim;       /* 下发给轴的修正 */
static uint32_t s_moves;
static uint32_t s_spike_left;     /* 还要加尖峰的样本数 */
static float    s_spike_n;        /* 尖峰幅值 N */
static bool     s_spike_on;       /* 当前样本带尖峰 */

/* 跑 n 个 1ms 周期；每 12ms 出一个新样本，轴下发后 20ms 到位 */
static void Run(force_ctrl_t *fc, uint32_t n, bool sensor_ok)
{
    static uint32_t s_move_tick = 0U;
    force_fb_t fb;
    int32_t trim;
    uint32_t i;

    for (i = 0U; i < n; i++) {
        s_now++;
        if ((s_now % 12U) == 0U) {
            s_seq++;
            s_spike_on = (s_spike_left > 0U);
            if (s_spike_on) {
                s_spike_left--;
            }
        }
        fb.valid = sensor_ok;
        fb.force_n = s_force_base + s_force_per_cnt * (float)s_cmd_trim +
                     (s_spike_on ? s_spike_n : 0.0f);
        fb.seq = s_seq;
        fb.stamp_ms = s_now - (s_now % 12U);
        if (Force_Ctrl_Step(fc, &fb, (s_now - s_move_tick) >= 20U, s_now, &trim)) {
            s_cmd_trim = trim;
            s_move_tick = s_now;
            s_moves++;
        }
    }
}

static void Env_Reset(float base, float per_cnt)
{
    s_now = 1000U;
    s_seq = 0U;
    s_force_base = base;
    s_force_per_cnt = per_cnt;
    s_cmd_trim = 0;
    s_moves = 0U;
    s_spike_left = 0U;
    s_spike_n = 0.0f;
    s_spike_on = false;
}

/* 下一个新样本起连续 n 个样本加 amp 尖峰 */
static void Spike(uint32_t n, float amp)
{
    s_spike_left = n;
    s_spike_n = amp;
}

/* 逐 ms 推进直到进入指定状态，最多 max_ms */
static bool Run_Until(force_ctrl_t *fc, force_state_e st, uint32_t max_ms)
{
    uint32_t i;

    for (i = 0U; i < max_ms; i++) {
        if (fc->state == st) {
            return true;
        }
        Run(fc, 1U, true);
    }
    return fc->state == st;
}

int main(void)
{
    force_ctrl_t fc;
    force_param_t p = Default_Param();
    force_param_t bad;

    printf("1. 参数校验\n");
    CHECK(Force_Param_Valid(&p, 100.0f), "默认测试参数应有效");
    CHECK(!Force_Param_Valid(&p, 0.0f), "目标力 0 应无效");
    bad = p; bad.kp_cnt_per_n = 0.0f;
    CHECK(!Force_Param_Valid(&bad, 100.0f), "增益 0 应无效");
    bad = p; bad.hold_drift_n = 1.0f;
    CHECK(!Force_Param_Valid(&bad, 100.0f), "漂移带小于目标带应无效");
    bad = p; bad.dir_sign = 0;
    CHECK(!Force_Param_Valid(&bad, 100.0f), "方向 0 应无效");
    CHECK(!Force_Ctrl_Start(&fc, &bad, 100.0f, 0U) && (fc.state == FORCE_ST_FAULT) &&
          (fc.err == FORCE_ERR_PARAM), "非法参数启动应锁存 FAULT/PARAM");

    printf("2. 从下方单向逼近到就绪\n");
    Env_Reset(90.0f, 0.01f);             /* 需 +1000 count 到 100 N */
    CHECK(Force_Ctrl_Start(&fc, &p, 100.0f, s_now), "合法参数应启动");
    Run(&fc, 3000U, true);
    CHECK(Force_Ctrl_Is_Ready(&fc), "应进入就绪");
    CHECK((s_cmd_trim > 0) && (fc.backoffs == 0U), "力不足时只向拉紧方向修正，无回退");
    CHECK((fc.last_n >= 98.0f) && (fc.last_n <= 102.0f), "就绪时力应在目标带内");
    CHECK(fc.have_f0 && (fc.f0_n > 89.9f) && (fc.f0_n < 90.1f), "F大0 应为微调前的力");

    printf("3. 方向为 -1 时修正方向取反\n");
    Env_Reset(90.0f, -0.01f);
    p.dir_sign = -1;
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 3000U, true);
    CHECK(Force_Ctrl_Is_Ready(&fc) && (s_cmd_trim < 0), "dir=-1 应向负方向修正并就绪");
    p.dir_sign = 1;

    printf("4. 超调：多退后重新逼近，回退次数受限\n");
    Env_Reset(110.0f, 0.01f);            /* 起点已超 10 N */
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 5000U, true);
    CHECK(Force_Ctrl_Is_Ready(&fc) && (fc.backoffs == 1U), "超调一次应回退一次后就绪");
    /* 回退 1000+300 到 97N，再向上逼近 300 到 100N：至少两次修正，最终约 -1000 */
    CHECK((s_moves >= 2U) && (s_cmd_trim <= -900) && (s_cmd_trim >= -1100),
          "回退应先退到目标下方再向上逼近");
    Env_Reset(110.0f, 0.0f);             /* 机构不响应：一直超调 */
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 5000U, true);
    CHECK((fc.state == FORCE_ST_FAULT) && (fc.err == FORCE_ERR_BACKOFF), "回退超限应失败");

    printf("5. 测力失效、累计修正超限、超时\n");
    Env_Reset(90.0f, 0.01f);
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 200U, true);
    Run(&fc, 5U, false);
    CHECK((fc.state == FORCE_ST_FAULT) && (fc.err == FORCE_ERR_SENSOR), "测力无效应失败，不降级");
    Env_Reset(50.0f, 0.0001f);           /* 需要 500000 count，超出上限 */
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 9000U, true);
    CHECK((fc.state == FORCE_ST_FAULT) && (fc.err == FORCE_ERR_TRIM_LIMIT), "累计修正超限应失败");
    Env_Reset(90.0f, 0.01f);
    p.adjust_timeout_ms = 30U;
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 500U, true);
    CHECK((fc.state == FORCE_ST_FAULT) && (fc.err == FORCE_ERR_TIMEOUT), "调节超时应失败");
    p.adjust_timeout_ms = 10000U;

    printf("6. 陈旧样本不推进\n");
    {
        force_fb_t fb;
        int32_t trim;
        Env_Reset(90.0f, 0.01f);
        (void)Force_Ctrl_Start(&fc, &p, 100.0f, 0U);
        fb.valid = true; fb.force_n = 90.0f; fb.seq = 1U; fb.stamp_ms = 100U;
        (void)Force_Ctrl_Step(&fc, &fb, true, 100U, &trim);      /* WAIT_MOVE，开始静置 */
        (void)Force_Ctrl_Step(&fc, &fb, true, 160U, &trim);      /* 静置结束 -> ADJUST */
        fb.stamp_ms = 160U;
        CHECK(!Force_Ctrl_Step(&fc, &fb, true, 160U, &trim) && (fc.moves == 0U),
              "序号未变的样本不应产生修正");
    }

    printf("7. 就绪后漂移撤销并重调，重调次数受限；冻结与取消\n");
    Env_Reset(90.0f, 0.01f);
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 3000U, true);
    s_force_base -= 6.0f;                /* 保载松弛 6 N */
    Run(&fc, 200U, true);                /* 两组测量值确认 */
    CHECK(!Force_Ctrl_Is_Ready(&fc) && (fc.relocks == 1U), "漂移超带应撤销就绪");
    Run(&fc, 3000U, true);
    CHECK(Force_Ctrl_Is_Ready(&fc), "重调后应再次就绪");
    s_force_base -= 6.0f;
    Run(&fc, 200U, true);
    CHECK((fc.state == FORCE_ST_FAULT) && (fc.err == FORCE_ERR_RELOCK), "重调超限应失败");
    Env_Reset(90.0f, 0.01f);
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    Run(&fc, 3000U, true);
    Force_Ctrl_Freeze(&fc);
    s_moves = 0U;
    s_force_base -= 20.0f;
    Run(&fc, 500U, true);
    CHECK((fc.state == FORCE_ST_FROZEN) && (s_moves == 0U) && !Force_Ctrl_Is_Ready(&fc),
          "冻结后不再修正且不报就绪");
    Force_Ctrl_Cancel(&fc);
    CHECK(fc.state == FORCE_ST_IDLE, "取消后应回 IDLE");

    printf("8. 多样本判定(V1.1)：去极值均值、出带确认\n");
    bad = p; bad.avg_num = 9U;
    CHECK(!Force_Param_Valid(&bad, 100.0f), "样本数超过 8 应无效");
    Env_Reset(90.0f, 0.01f);
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    CHECK(fc.avg_num == 6U, "avg_num=0 应取默认 6");
    /* ADJUST 首组含 1 个 +100 N 尖峰：被剔除，仍按 90 N 向上修正，不误判超调 */
    Spike(1U, 100.0f);
    Run(&fc, 3000U, true);
    CHECK(Force_Ctrl_Is_Ready(&fc) && (fc.backoffs == 0U) && (s_cmd_trim > 0),
          "单个尖峰不应造成回退");
    CHECK((fc.f0_n > 89.9f) && (fc.f0_n < 90.1f), "F大0 应不受尖峰影响");
    /* READY 中 3 个连续 +20 N 尖峰：最多一组出带，不撤销就绪 */
    s_moves = 0U;
    Spike(3U, 20.0f);
    Run(&fc, 500U, true);
    CHECK(Force_Ctrl_Is_Ready(&fc) && (fc.relocks == 0U) && (s_moves == 0U),
          "短暂尖峰不应撤销就绪");
    /* SETTLE 中 3 个连续 -20 N 尖峰：不修正、不回退，最终就绪 */
    Env_Reset(90.0f, 0.01f);
    p.settle_ms = 1000U;
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    CHECK(Run_Until(&fc, FORCE_ST_SETTLE, 3000U), "应进入稳定计时");
    s_moves = 0U;
    Spike(3U, -20.0f);
    Run(&fc, 2000U, true);
    CHECK(Force_Ctrl_Is_Ready(&fc) && (s_moves == 0U) && (fc.backoffs == 0U),
          "稳定计时中短暂尖峰不应修正");
    /* SETTLE 中持续偏离(真实变化)：确认后照常修正 */
    Env_Reset(90.0f, 0.01f);
    (void)Force_Ctrl_Start(&fc, &p, 100.0f, s_now);
    CHECK(Run_Until(&fc, FORCE_ST_SETTLE, 3000U), "应再次进入稳定计时");
    s_moves = 0U;
    s_force_base -= 5.0f;
    Run(&fc, 3000U, true);
    CHECK((s_moves >= 1U) && Force_Ctrl_Is_Ready(&fc), "持续偏离应确认后修正并再次就绪");
    p.settle_ms = 100U;

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
