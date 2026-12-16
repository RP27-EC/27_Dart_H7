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
#include "drv_can.h"
#include "cmsis_os.h"

#if DART_IWDG_ENABLE
#include "iwdg.h"
#endif

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  模块初始化(调度器启动前)
 */
volatile dart_wdg_stat_t g_wdg_stat;     /* 看门狗统计 */
static volatile uint32_t s_alive;        /* 本窗口已报到的任务位 */
static volatile bool     s_wdg_long;     /* 正在写 Flash，不喂、不计缺席 */

/**
 * @brief  读取并清除 RCC 复位标志
 * @note   上电复位同时置 BOR、PIN 标志，按看门狗→软件→上电→欠压→复位键判断
 */
static dart_reset_e Dart_Reset_Cause(void)
{
    dart_reset_e cause;

    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST) != 0U) {
        cause = DART_RESET_IWDG;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != 0U) {
        cause = DART_RESET_SOFT;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != 0U) {
        cause = DART_RESET_POWER_ON;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) != 0U) {
        cause = DART_RESET_BROWNOUT;
    } else {
        cause = DART_RESET_PIN;
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();
    return cause;
}

/**
 * @brief  存活检查：窗口内控制、通信任务都报到才喂狗
 * @note   MonitorTask 调用；写 Flash 期间通信任务被卡住，不喂也不计缺席，
 *         此时看门狗已放宽到约 8 s
 */
static void Dart_Wdg_Check(uint32_t now)
{
    static uint32_t s_win_ms;   /* 窗口起点 */
    uint32_t alive;

    if ((now - s_win_ms) < DART_WDG_WINDOW_MS) {
        return;
    }
    s_win_ms = now;
    taskENTER_CRITICAL();
    alive = s_alive;
    s_alive = 0U;
    taskEXIT_CRITICAL();
    if (s_wdg_long) {
        return;
    }
    if ((alive & DART_ALIVE_ALL) == DART_ALIVE_ALL) {
        g_wdg_stat.feed_cnt++;
#if DART_IWDG_ENABLE
        (void)HAL_IWDG_Refresh(&hiwdg1);
#endif
    } else {
        g_wdg_stat.miss_cnt++;
        g_wdg_stat.miss_mask = DART_ALIVE_ALL & ~alive;
    }
}

/**
 * @brief  任务报到
 */
static void Dart_Wdg_Alive(uint32_t bit)
{
    taskENTER_CRITICAL();
    s_alive |= bit;
    taskEXIT_CRITICAL();
}

/**
 * @brief  写 Flash 前调用：看门狗切到 64 分频(约 8 s)
 * @note   只在通信任务里调用；先置标志，避免监控任务在重配途中喂狗
 */
void Dart_Wdg_Long_Begin(void)
{
    s_wdg_long = true;
    g_wdg_stat.long_cnt++;
#if DART_IWDG_ENABLE
    hiwdg1.Init.Prescaler = IWDG_PRESCALER_64;
    (void)HAL_IWDG_Init(&hiwdg1);
#endif
}

/**
 * @brief  写 Flash 后调用：恢复 4 分频(约 512 ms)，重配时已喂狗
 */
void Dart_Wdg_Long_End(void)
{
#if DART_IWDG_ENABLE
    hiwdg1.Init.Prescaler = IWDG_PRESCALER_4;
    (void)HAL_IWDG_Init(&hiwdg1);
#endif
    s_wdg_long = false;
}

void Dart_App_Init(void)
{
    g_wdg_stat.reset_cause = (uint32_t)Dart_Reset_Cause();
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
        if (g_wdg_stat.reset_cause != (uint32_t)DART_RESET_POWER_ON) {
            (void)Log_Event(LOG_EVT_RESET, (int32_t)g_wdg_stat.reset_cause);
        }
        (void)Log_Printf(LOG_LVL_INFO, "\xE8\xBF\x90\xE8\xA1\x8C\xE6\xA1\xA3\xE4\xBD\x8D\xEF\xBC\x9A%s%s",  /* 运行档位：%s%s */
                         (DART_RUN_MODE == DART_RUN_MATCH) ? "\xE6\xAF\x94\xE8\xB5\x9B" :  /* 比赛 */
                         (DART_RUN_MODE == DART_RUN_TRAIN) ? "\xE8\xAE\xAD\xE7\xBB\x83" : "\xE8\xB0\x83\xE8\xAF\x95",  /* 训练 | 调试 */
                         (DART_TRAIN_REHEARSAL != 0) ? "(\xE8\xB5\x9B\xE5\x89\x8D\xE5\xBD\xA9\xE6\x8E\x92)" : "");  /* (赛前彩排) */
    }
    Dart_Wdg_Alive(DART_ALIVE_CONTROL);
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
    rc_sensor.heart_beat(&rc_sensor);
    Dart_Motor_Heart_Beat();

    Fault_Update(FAULT_RC_OFFLINE,
                 (rc_sensor.work_state != DEV_ONLINE) || (rc_sensor.errno != NONE_ERR));
    Fault_Update(FAULT_LOADER_L_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_LOADER_L));
    Fault_Update(FAULT_LOADER_R_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_LOADER_R));
    Fault_Update(FAULT_TENSION_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_TENSION));
    Fault_Update(FAULT_YAW_OFFLINE, !Dart_Motor_Is_Online(DART_MOTOR_YAW));
    Fault_Update(FAULT_CAN_INIT, !CAN_Init_Ok());

    Dart_Wdg_Check(now);
}

/**
 * @brief  外设轮询周期，CommunityTask 每 10ms 调用
 * @note   去皮只在未储能且无单发流程时允许(已标定通道另需解锁，
 *         装机后不再去皮)；参数保存只在 SAFE、无输出、
 *         未回退时允许(擦扇区会让 CPU 停顿约 1~2 s)
 */
void Dart_App_Community_Step(uint32_t now)
{
    Dart_Wdg_Alive(DART_ALIVE_COMM);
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
