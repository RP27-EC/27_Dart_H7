/**
 ******************************************************************************
 * @file    dart_app.c
 * @author  RobotPilots 镖架电控
 * @brief   镖架应用入口实现
 * @version V0.1
 * @date    2026-11-02
 ******************************************************************************
 * @attention
 *  控制周期内顺序固定：遥控快照 -> 状态机 -> 各机构计算 -> 输出。
 *  output_enabled=false 时在发送前统一清零电机输出，作为最后一道保护。
 *  V1.0：上电载入 Flash 参数；CommunityTask 中处理测力、裁判、日志与参数保存。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "dart_app.h"
#include "dart_fsm.h"
#include "rc_cmd.h"
#include "fault.h"
#include "rc_sensor.h"
#include "dart_motor.h"
#include "servo.h"
#include "loadcell.h"
#include "tf_log.h"
#include "loader.h"
#include "tension.h"
#include "yaw.h"
#include "trigger.h"
#include "feeder.h"
#include "judge_protocol.h"
#include "vision_protocol.h"
#include "screen_protocol.h"
#include "link24g_protocol.h"
#include "led_rule.h"
#include "buzzer.h"
#include "dart_param.h"

#if DART_IWDG_ENABLE
#include "iwdg.h"
#endif

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  模块初始化(调度器启动前)
 */
void Dart_App_Init(void)
{
    uint32_t now = HAL_GetTick();

    Fault_Init();
    Rc_Cmd_Init();
    Loader_Init();
    Tension_Init();
    Yaw_Init();
    Trigger_Init(now);
    Feeder_Init();
    Judge_Init();
    Vision_Init();
    Screen_Init();
    Link24g_Init();
    Dart_Fsm_Init();
    /* 测力与变力已有默认值，再用 Flash 中的标定与力闭环配置覆盖 */
    Dart_Param_Init();
    /* NOTE: 上电事件在控制任务首周期记录；调度器启动前进入临界区会屏蔽中断至启动 */
}

/**
 * @brief  控制周期，ControlTask 每 1ms 调用
 */
void Dart_App_Control_Step(uint32_t now)
{
    static bool s_boot_logged = false;   /* 上电事件已记录 */

    if (!s_boot_logged) {
        s_boot_logged = true;
        (void)Log_Event(LOG_EVT_BOOT, (int32_t)DART_FW_VERSION);
    }
    Rc_Cmd_Update(now);
    Dart_Fsm_Step(now);

    Loader_Step(now);
    Tension_Step(now);
    Yaw_Step(now);
    Trigger_Step(now);
    Feeder_Step(now);

    if (!Dart_Fsm_Get()->output_enabled) {
        Dart_Motor_Zero_Output();
    }
    Dart_Motor_Send();
    Servo_Output_All();
}

/**
 * @brief  监控周期，MonitorTask 每 1ms 调用：心跳与在线类故障
 */
void Dart_App_Monitor_Step(uint32_t now)
{
    (void)now;
    rc_sensor.heart_beat(&rc_sensor);
    Dart_Motor_Heart_Beat();

    Fault_Update(FAULT_RC_OFFLINE,
                 (rc_sensor.work_state != DEV_ONLINE) || (rc_sensor.errno != NONE_ERR));
    Fault_Update(FAULT_LOADER_L_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_LOADER_L));
    Fault_Update(FAULT_LOADER_R_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_LOADER_R));
    Fault_Update(FAULT_TENSION_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_TENSION));
    Fault_Update(FAULT_YAW_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_YAW));

#if DART_IWDG_ENABLE
    (void)HAL_IWDG_Refresh(&hiwdg1);
#endif
}

/**
 * @brief  外设轮询周期，CommunityTask 每 10ms 调用
 * @note   去皮只在未储能且无单发流程时允许；参数保存只在 SAFE、无输出、
 *         未回退时允许(擦扇区会让 CPU 停顿约 1~2 s)
 */
void Dart_App_Community_Step(uint32_t now)
{
    const dart_fsm_t *fsm = Dart_Fsm_Get();
    bool idle = (fsm->step == SHOT_IDLE) || (fsm->step == SHOT_ABORTED);

    Loadcell_Set_Tare_Allowed(idle && (fsm->energy != ENERGY_STORED));
    Dart_Param_Poll((fsm->mode == DART_MODE_SAFE) && !fsm->output_enabled && !fsm->retreat_active);
    Judge_Poll(now);
    Vision_Poll(now);
    Screen_Poll(now);
    Link24g_Poll(now);
    Loadcell_Poll(now);
    Log_Poll(now);
}

/**
 * @brief  指示灯与提示音，LedTask 每 50ms 调用
 *         妙板单颗 WS2812，按优先级只显示一种状态，规则见 led_rule.h
 */
void Dart_App_Led_Step(uint32_t now)
{
    static bool s_was_zeroing = false;   /* 上一周期是否有轴在找零 */
    static uint32_t s_last_fault = 0U;   /* 上一周期故障位图 */
    const dart_fsm_t *fsm = Dart_Fsm_Get();
    uint32_t fault_mask = Fault_Get_Mask();
    bool zeroing = (Loader_Axis()->status == MECH_AXIS_ZEROING) ||
                   (Tension_Axis()->status == MECH_AXIS_ZEROING) ||
                   (Yaw_Axis()->status == MECH_AXIS_ZEROING);
    led_rule_in_t led_in;
    led_rule_out_t led_out;

    /* 提示音：找零全部完成、出现新故障 */
    if (s_was_zeroing && !zeroing &&
        Loader_Axis()->zeroed && Tension_Axis()->zeroed && Yaw_Axis()->zeroed) {
        Buzzer_Play(BUZZER_TONE_ZERO_DONE);
    }
    if ((fault_mask & ~s_last_fault) != 0U) {
        Buzzer_Play(BUZZER_TONE_FAULT);
    }
    s_was_zeroing = zeroing;
    s_last_fault = fault_mask;
    Buzzer_Step(now);

    led_in.stored         = (fsm->step == SHOT_ARMED) || (fsm->energy == ENERGY_STORED);
    led_in.fault          = (fault_mask != 0U);
    led_in.aborted        = (fsm->step == SHOT_ABORTED);
    led_in.zeroing        = zeroing;
    led_in.energy_unknown = (fsm->energy == ENERGY_UNKNOWN);
    led_in.rc_online      = Rc_Cmd_Get()->online;
    led_in.motors_online  = Dart_Motor_All_Online();
    led_out = Led_Rule_Select(&led_in, now);
    Led_Set(led_out.color, led_out.on);
    Led_Flush();
}
