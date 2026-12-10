/**
 * @file    check_servo.c
 * @brief   上位机纯逻辑检查：servo.c 调试接管(g_servo_debug)的初值、准入与撒放器拦截
 * @note    PWM 用假实现记录最后写入的脉宽。需 DART_TEST_MODE=1(调试接管才编译)。
 *          结论只表示"逻辑符合预期"，不代表功能或实机验证。
 */
#include <stdio.h>
#include "servo.h"

static int s_fail = 0;
static int s_pass = 0;

#define CHECK(cond, msg)                                              \
    do {                                                              \
        if (cond) { s_pass++; }                                       \
        else { s_fail++; printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } \
    } while (0)

/* ---------- 假 PWM ---------- */
static uint16_t s_pwm[PWM_SERVO_CH_NUM];   /* 最后写入脉宽 µs */

void PWM_Servo_Set_Pulse(pwm_servo_ch_e ch, uint16_t pulse_us)
{
    s_pwm[ch] = pulse_us;
}

/* 一个控制周期：先下发准入，再输出 */
static void Cycle(bool allow, bool trigger_allow)
{
    Servo_Debug_Permit(allow, trigger_allow);
    Servo_Output_All();
}

int main(void)
{
#if !SERVO_DEBUG_ENABLE
    printf("DART_TEST_MODE=0：调试接管未编译，跳过\n");
    return 0;
#else
    printf("1. 上电与初值\n");
    Servo_Init();
    CHECK((s_pwm[PWM_SERVO_CH1] == TRIGGER_PULSE_LOCK) && (s_pwm[PWM_SERVO_CH2] == FEEDER_LIFT_A_PULSE_HOME) &&
          (s_pwm[PWM_SERVO_CH3] == FEEDER_LIFT_B_PULSE_HOME) && (s_pwm[PWM_SERVO_CH4] == FEEDER_STOP_PULSE_LOCK),
          "上电输出初始脉宽");
    g_servo_debug.enable = 1U;
    Cycle(true, true);
    CHECK((g_servo_debug.enable == 1U) && (s_pwm[PWM_SERVO_CH1] == TRIGGER_PULSE_LOCK) &&
          (s_pwm[PWM_SERVO_CH2] == FEEDER_LIFT_A_PULSE_HOME) && (s_pwm[PWM_SERVO_CH3] == FEEDER_LIFT_B_PULSE_HOME) &&
          (s_pwm[PWM_SERVO_CH4] == FEEDER_STOP_PULSE_LOCK),
          "角度初值等于上电脉宽：只写 enable=1 舵机不动(撒放器不会被打到释放位以外)");

    printf("2. 安全档内接管\n");
    g_servo_debug.angle_deg[SERVO_TRIGGER] = 30.0f;
    g_servo_debug.angle_deg[SERVO_LIFT_B] = 100.0f;
    Cycle(true, true);
    CHECK((s_pwm[PWM_SERVO_CH1] == 722U) && (s_pwm[PWM_SERVO_CH3] == 1241U) && (g_servo_debug.trig_block == 0U),
          "安全档且未储能：撒放器与供弹都按角度输出");
    CHECK((g_servo_debug.pulse_us[SERVO_TRIGGER] == 722U) && (g_servo_debug.pulse_us[SERVO_LIFT_B] == 1241U),
          "pulse_us 回显实际输出");

    printf("3. 已储能拦截撒放器\n");
    Cycle(true, false);
    CHECK((s_pwm[PWM_SERVO_CH1] == TRIGGER_PULSE_LOCK) && (s_pwm[PWM_SERVO_CH3] == 1241U) &&
          (g_servo_debug.trig_block == 1U) && (g_servo_debug.enable == 1U),
          "储能为 STORED：撒放器回状态机脉宽，供弹仍接管，trig_block=1");

    printf("4. 离开安全档\n");
    Cycle(false, true);
    CHECK((g_servo_debug.enable == 0U) && (s_pwm[PWM_SERVO_CH1] == TRIGGER_PULSE_LOCK) &&
          (s_pwm[PWM_SERVO_CH3] == FEEDER_LIFT_B_PULSE_HOME) && (g_servo_debug.trig_block == 0U),
          "非安全档：enable 被清零，全部回状态机脉宽");
    Cycle(true, true);
    CHECK((g_servo_debug.enable == 0U) && (s_pwm[PWM_SERVO_CH3] == FEEDER_LIFT_B_PULSE_HOME),
          "回到安全档不自动恢复接管，须重新写 enable=1");
    g_servo_debug.enable = 1U;
    Cycle(false, true);
    CHECK((g_servo_debug.enable == 0U) && (s_pwm[PWM_SERVO_CH3] == FEEDER_LIFT_B_PULSE_HOME),
          "非安全档写 enable=1 当周期即被清除，不输出调试角");

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
#endif
}
