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
 *  V1.8：状态机之后下发舵机调试接管准入(仅安全档，已储能不接管撒放器)。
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
#include "led.h"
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
    const dart_fsm_t *fsm;

    if (!s_boot_logged) {
        s_boot_logged = true;
        (void)Log_Event(LOG_EVT_BOOT, (int32_t)DART_FW_VERSION);
        (void)Log_Printf(LOG_LVL_INFO, "RUN_MODE=%d rehearsal=%d", (int)DART_RUN_MODE, (int)DART_TRAIN_REHEARSAL);
    }
    Rc_Cmd_Update(now);
    Dart_Fsm_Step(now);
    fsm = Dart_Fsm_Get();
    /* 舵机调试接管仅限安全档 */
    Servo_Debug_Permit((fsm->mode == DART_MODE_SAFE) && !fsm->retreat_active,
                       fsm->energy != ENERGY_STORED);

    Loader_Step(now);
    Tension_Step(now);
    Yaw_Step(now);
    Trigger_Step(now);
    Feeder_Step(now);

    if (!fsm->output_enabled) {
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
 * @note   去皮只在未储能且无单发流程时允许(已标定通道另需解锁，
 *         装机后不再去皮)；参数保存只在 SAFE、无输出、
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
 * @brief  心跳灯与上电提示音，LedTask 每 50ms 调用
 *         无故障绿色闪、有故障红色闪(1 Hz)；停闪说明 LedTask 已不运行。
 *         储能、找零、中止等状态看串口屏，灯不再区分。
 */
void Dart_App_Led_Step(uint32_t now)
{
    led_color_e color = (Fault_Get_Mask() != 0U) ? LED_COLOR_RED : LED_COLOR_GREEN;
    bool on = ((now / DART_LED_BLINK_MS) % 2U) == 0U;

    Buzzer_Step(now);
    Led_Set(color, on);
    Led_Flush();
}
