/**
 * @file    check_feeder.c
 * @brief   上位机纯逻辑检查：feeder.c 的三个供弹动作、中止挡回、发序规则
 * @note    舵机用假实现记录最后下发的脉宽；脉宽来自 overlay(互不相同的假值)。
 *          结论只表示"逻辑符合预期"，不代表功能或实机验证。
 */
#include <stdio.h>
#include "feeder.h"
#include "servo.h"

static int s_fail = 0;
static int s_pass = 0;

#define CHECK(cond, msg)                                              \
    do {                                                              \
        if (cond) { s_pass++; }                                       \
        else { s_fail++; printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } \
    } while (0)

/* ---------- 假舵机 ---------- */
static uint16_t s_pulse[SERVO_NUM];   /* 最后下发脉宽 */
static int s_set_cnt[SERVO_NUM];      /* 下发次数 */

void Servo_Set_Pulse(servo_id_e id, uint16_t pulse_us, uint32_t settle_ms, uint32_t now)
{
    (void)settle_ms;
    (void)now;
    s_pulse[id] = pulse_us;
    s_set_cnt[id]++;
}

static uint32_t s_now = 1000U;

static void Run(uint32_t ms)
{
    uint32_t i;

    for (i = 0U; i < ms; i++) {
        s_now++;
        Feeder_Step(s_now);
    }
}

int main(void)
{
    printf("1. 剪叉降/升\n");
    Feeder_Init();
    CHECK(Feeder_Request(FEEDER_ACT_LOWER, s_now), "空闲时应接受降剪叉");
    CHECK((s_pulse[SERVO_LIFT_A] == FEEDER_LIFT_A_PULSE_DOWN) && (s_pulse[SERVO_LIFT_B] == FEEDER_LIFT_B_PULSE_DOWN),
          "两只剪叉应同时下发降下脉宽");
    CHECK(!Feeder_Request(FEEDER_ACT_RAISE, s_now), "执行中应拒绝新动作");
    Run(FEEDER_LIFT_MOVE_MS - 1U);
    CHECK(Feeder_Get_Status() == FEEDER_RUNNING, "未到时间不应完成");
    Run(1U);
    CHECK(Feeder_Get_Status() == FEEDER_DONE, "到时间应完成");
    CHECK(!Feeder_Request(FEEDER_ACT_RAISE, s_now), "未确认 DONE 前应拒绝");
    Feeder_Ack();
    CHECK(Feeder_Request(FEEDER_ACT_RAISE, s_now) &&
          (s_pulse[SERVO_LIFT_A] == FEEDER_LIFT_A_PULSE_HOME), "确认后应可升剪叉");
    Run(FEEDER_LIFT_MOVE_MS);
    CHECK(Feeder_Get_Status() == FEEDER_DONE, "升剪叉完成");
    Feeder_Ack();

    printf("2. 储弹放行一枚：放行保持后立即挡回\n");
    s_set_cnt[SERVO_LIFT_A] = 0;
    CHECK(Feeder_Request(FEEDER_ACT_DROP, s_now) && (s_pulse[SERVO_STOPPER] == FEEDER_STOP_PULSE_OPEN),
          "放行应打开限位");
    Run(FEEDER_DROP_OPEN_MS - 1U);
    CHECK(s_pulse[SERVO_STOPPER] == FEEDER_STOP_PULSE_OPEN, "保持时间内限位应开着");
    Run(1U);
    CHECK(s_pulse[SERVO_STOPPER] == FEEDER_STOP_PULSE_LOCK, "保持时间到应立即挡回");
    CHECK(Feeder_Get_Status() == FEEDER_RUNNING, "挡回等待期间仍在执行");
    Run(FEEDER_DROP_CLOSE_MS);
    CHECK(Feeder_Get_Status() == FEEDER_DONE, "挡回等待后完成");
    CHECK(s_set_cnt[SERVO_LIFT_A] == 0, "放行不应动剪叉");
    Feeder_Ack();

    printf("3. 放行中被中止：下一周期挡回，需确认后才能再动作\n");
    (void)Feeder_Request(FEEDER_ACT_DROP, s_now);
    Run(10U);
    Feeder_Abort();
    CHECK(Feeder_Get_Status() == FEEDER_ABORTED, "中止后为 ABORTED");
    CHECK(s_pulse[SERVO_STOPPER] == FEEDER_STOP_PULSE_OPEN, "中止当周期尚未挡回");
    Run(1U);
    CHECK(s_pulse[SERVO_STOPPER] == FEEDER_STOP_PULSE_LOCK, "中止后下一周期应挡回");
    CHECK(!Feeder_Request(FEEDER_ACT_LOWER, s_now), "ABORTED 未确认应拒绝");
    CHECK(Feeder_Request_Home(s_now) && (Feeder_Get_Status() == FEEDER_IDLE), "回初始位应清除 ABORTED");

    printf("4. 降剪叉中被中止：剪叉保持，不挡回也不回位\n");
    (void)Feeder_Request(FEEDER_ACT_LOWER, s_now);
    s_set_cnt[SERVO_STOPPER] = 0;
    s_set_cnt[SERVO_LIFT_A] = 0;
    Feeder_Abort();
    Run(5U);
    CHECK((s_set_cnt[SERVO_STOPPER] == 0) && (s_set_cnt[SERVO_LIFT_A] == 0), "剪叉中止后不应再下发");
    Feeder_Ack();

    printf("5. 发序规则(剪叉槽预装=%d)\n", DART_FEED_SLOT_PRELOAD);
    CHECK(!Feeder_Shot_Needs_Feed(1U) && Feeder_Shot_Needs_Feed(2U) && Feeder_Shot_Needs_Feed(4U) &&
          !Feeder_Shot_Needs_Feed(5U), "第 2~4 发需送镖勾镖");
#if DART_FEED_SLOT_PRELOAD
    CHECK(!Feeder_Shot_Needs_Drop(1U) && Feeder_Shot_Needs_Drop(2U) && Feeder_Shot_Needs_Drop(3U) &&
          !Feeder_Shot_Needs_Drop(4U), "预装：第 2、3 发放行");
#else
    CHECK(Feeder_Shot_Needs_Drop(1U) && Feeder_Shot_Needs_Drop(3U) && !Feeder_Shot_Needs_Drop(4U),
          "不预装：第 1~3 发放行");
#endif

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
