/**
 * @file    check_fsm.c
 * @brief   上位机纯逻辑检查：dart_fsm.c 的模式映射、SAFE 受控回退、人工卸力判定
 * @note    依赖 fakes.c 替代机构模块；结论只表示"逻辑符合预期"，不代表功能或实机验证。
 *          构建运行见同目录 README.md。
 */
#include <stdio.h>
#include "fakes.h"

static int s_fail = 0;
static int s_pass = 0;

#define CHECK(cond, msg)                                              \
    do {                                                              \
        if (cond) { s_pass++; }                                       \
        else { s_fail++; printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } \
    } while (0)

static uint32_t s_now = 1000U;
static bool g_force_fixed = false;   /* true：测力样本时刻不再更新 */

/* 一个控制周期：设置遥控快照后调用状态机，拨轮事件只保持一个周期 */
static void Tick(rc_lever_e s1, rc_lever_e s2, rc_wheel_evt_e wheel, uint32_t dt)
{
    s_now += dt;
    g_rc.online = true;
    g_rc.safe_seen = true;
    g_rc.s1 = s1;
    g_rc.s2 = s2;
    g_rc.wheel_evt = wheel;
    if (!g_force_fixed) {
        g_force_stamp = s_now;
    }
    Dart_Fsm_Step(s_now);
    g_rc.wheel_evt = RC_WHEEL_EVT_NONE;
}

static void Boot(void)
{
    Fakes_Reset();
    Dart_Fsm_Init();
    s_now = 1000U;
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 1U);
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, HOOK_CLEAR_HOLD_MS);   /* 拉力低，证实没扣着 */
}

/* 上电时就是给定测力状态(扣着重启、测力断) */
static void Boot_Force(float force_n, bool valid)
{
    Fakes_Reset();
    g_force_n = force_n;
    g_force_valid = valid;
    Dart_Fsm_Init();
    s_now = 1000U;
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 1U);
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 5000U);
}

/* 手动模式 S2 上：拨轮 3 秒内上拨两次，走卸力流程直到完成 */
static void Do_Unload(void)
{
    int guard;

    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 500U);
    for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->unload_step != UNLOAD_IDLE); guard++) {
        Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 100U);
    }
}

/* 半自动 S2 上开始一发，推进到指定步骤后停住(关闭自动到位) */
static void Run_Shot_Until(shot_step_e stop_at)
{
    int guard;

    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->step != stop_at); guard++) {
        Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    }
    g_auto_arrive = false;
}

static void Check_Mode_Mapping(void)
{
    printf("1. 模式映射(上 手动 / 中 半自动 / 下 安全)\n");
    Boot();
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 1U);
    CHECK(Dart_Fsm_Get()->mode == DART_MODE_MANUAL, "S1 上 应为手动");
    Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 1U);
    CHECK(Dart_Fsm_Get()->mode == DART_MODE_SEMI_AUTO, "S1 中 应为半自动");
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 1U);
    CHECK(Dart_Fsm_Get()->mode == DART_MODE_SAFE, "S1 下 应为安全");
}

static void Check_Unload(void)
{
    printf("2. 人工卸力\n");
    Boot();
    CHECK(Dart_Fsm_Get()->energy == ENERGY_RELEASED, "上电储能应默认 RELEASED");

    /* 模拟带储能意外重启(拉力 >= 90N)：禁止直接开锁，必须走双拨卸力 */
    g_force_n = 120.0f;
    g_loader_axis.zeroed = false;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 500U);
    CHECK((Dart_Fsm_Get()->last_unload_deny & UNLOAD_DENY_NOT_ZEROED) != 0U, "未找零应拒绝卸力");
    CHECK(g_trigger_release_cnt == 0, "被拒时不得打开撒放器");

    Boot();
    g_force_n = 120.0f;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK(Dart_Fsm_Get()->unload_step == UNLOAD_IDLE, "单次上拨不应启动卸力");
    CHECK(g_trigger_release_cnt == 0, "单次上拨不得打开撒放器");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 500U);
    CHECK(Dart_Fsm_Get()->unload_step == UNLOAD_CATCH, "二次上拨应进入接住第一段(快速到 MID)");
    CHECK(g_loader_last_speed == LOADER_SPEED_FAST, "接住第一段应快速");
    CHECK(g_trigger_release_cnt == 0, "接住前不得打开撒放器");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((Dart_Fsm_Get()->unload_step == UNLOAD_CATCH_SLOW) && (g_loader_last_speed == LOADER_SPEED_SLOW),
          "到 MID 后应慢速到接住位");
    CHECK(g_trigger_release_cnt == 0, "慢速接住完成前不得开锁");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->unload_step == UNLOAD_OPEN, "到接住位后应开锁");
    CHECK((g_trigger_release_cnt == 1) && (g_loader_pos == LOADER_AT_CATCH), "开锁时上膛应在接住位");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 100U);
    CHECK(Dart_Fsm_Get()->unload_step == UNLOAD_OPEN, "开锁等待时间未到不应送回");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, TRIGGER_SETTLE_MS + UNLOAD_OPEN_HOLD_MS);
    CHECK(Dart_Fsm_Get()->unload_step == UNLOAD_RETURN, "等待后应限速送回");
    CHECK(g_loader_last_speed == LOADER_SPEED_RETREAT, "送回应使用回退限速");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((Dart_Fsm_Get()->unload_step == UNLOAD_IDLE) &&
          (Dart_Fsm_Get()->energy == ENERGY_RELEASED), "送回 UP 后储能应为 RELEASED");

    Boot();
    g_force_n = 120.0f;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 500U);
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_DOWN, 10U);
    CHECK(Dart_Fsm_Get()->unload_step == UNLOAD_IDLE, "卸力中拨轮下拨应中止");
}

static void Check_Retreat(void)
{
    printf("3. SAFE 受控回退\n");

    /* 3a 下拉途中拨到 SAFE：回退 */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_LOAD_DOWN);
    CHECK(Dart_Fsm_Get()->step == SHOT_LOAD_DOWN, "应停在 LOAD_DOWN");
    CHECK(g_loader_last_speed == LOADER_SPEED_PULL, "MID->DOWN 下拉应使用下拉限速");
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->retreat_active, "下拉途中进入 SAFE 应回退");
    CHECK(Dart_Fsm_Get()->output_enabled, "回退期间应保持输出");
    CHECK(g_loader_last_speed == LOADER_SPEED_RETREAT, "回退应使用回退限速");
    CHECK(Dart_Fsm_Get()->abort_step == SHOT_LOAD_MID, "恢复入口应退回 LOAD_MID");
    g_auto_arrive = true;
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(!Dart_Fsm_Get()->retreat_active && !Dart_Fsm_Get()->output_enabled, "到 UP 后应结束并清零");

    /* 3b 遥控离线同样回退 */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_LOAD_DOWN);
    g_rc.online = false;
    s_now += 10U;
    Dart_Fsm_Step(s_now);
    CHECK(Dart_Fsm_Get()->retreat_active, "下拉途中遥控离线应回退");

    /* 3c 锁止后回升途中：锁止只按时间推定，同样先送回再断输出，储能保持 */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_LOAD_RETURN);
    g_loader_pos = LOADER_AT_DOWN;
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->retreat_active && Dart_Fsm_Get()->output_enabled, "锁止后上膛不在顶也应回退");
    CHECK((Dart_Fsm_Get()->abort_step == SHOT_LOAD_RETURN) && (Dart_Fsm_Get()->energy == ENERGY_STORED),
          "锁止后回退应保留恢复入口与储能状态");

    /* 3d 上膛堵转/超时故障(电机在线，故障时仍顶住)：恢复保持后回退，避免失能回弹 */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_LOAD_DOWN);
    g_loader_axis.status = MECH_AXIS_FAULT;
    g_loader_axis.err = MECH_AXIS_ERR_STALL;
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->retreat_active && Dart_Fsm_Get()->output_enabled, "上膛堵转故障进入 SAFE 应回退");
    CHECK((g_loader_axis.status == MECH_AXIS_MOVING) && (g_loader_axis.err == MECH_AXIS_ERR_NONE),
          "回退前应清故障并按回退限速去 UP");
    CHECK(g_loader_last_speed == LOADER_SPEED_RETREAT, "故障回退应使用回退限速");

    /* 3d' 上膛离线故障：无法控制，不回退 */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_LOAD_DOWN);
    g_loader_axis.status = MECH_AXIS_FAULT;
    g_loader_axis.err = MECH_AXIS_ERR_OFFLINE;
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(!Dart_Fsm_Get()->retreat_active && !Dart_Fsm_Get()->output_enabled, "上膛离线故障时不应回退");

    /* 3e LOCK 中止 -> 回退 -> 恢复被拒 */
    Boot();
    Do_Unload();
    g_trigger_lock_instant = false;
    Run_Shot_Until(SHOT_LOCK);
    g_auto_arrive = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_DOWN, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) && (Dart_Fsm_Get()->energy == ENERGY_UNKNOWN),
          "LOCK 中止后储能应为 UNKNOWN");
    g_auto_arrive = false;   /* 避免回退在同一周期内完成 */
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->retreat_active, "LOCK 中止进入 SAFE 应回退");
    CHECK(Dart_Fsm_Get()->abort_step == SHOT_LOAD_MID, "LOCK 回退后恢复入口应为 LOAD_MID");
    g_auto_arrive = true;
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) &&
          ((Dart_Fsm_Get()->last_start_deny & START_DENY_ENERGY_UNKNOWN) != 0U),
          "LOCK 中止回退后恢复应被拒");
}

static void Check_Direct_Release(void)
{
    int guard;

    printf("4. 确认无储能时直接切换撒放器\n");
    Boot();
    Do_Unload();
    /* 打完一整发：结束后撒放器锁止、储能 RELEASED */
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->step != SHOT_ARMED); guard++) {
        Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    }
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->step != SHOT_IDLE); guard++) {
        Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 1000U);
    }
    CHECK((Dart_Fsm_Get()->step == SHOT_IDLE) && (g_trigger == TRIGGER_LOCKED) &&
          (Dart_Fsm_Get()->energy == ENERGY_RELEASED), "一发结束应锁止且 RELEASED");
#if DART_LINK24G_ENABLE
    CHECK((g_link_sync_cnt == 1) && (g_link_sync_shot == 1U), "释放时应发出 1 次出镖同步，发序为 1");
#else
    CHECK(g_link_sync_cnt == 0, "2.4G 关闭时不应发出镖同步");
#endif
    CHECK(g_shot_inc_cnt == 1, "释放一发，累计测试次数 +1");
    g_trigger_release_cnt = 0;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger_release_cnt == 1) && (Dart_Fsm_Get()->unload_step == UNLOAD_IDLE),
          "RELEASED 时单次上拨应直接打开，不走卸力");
}

static void Check_Auto_Zero_And_Deny(void)
{
    printf("5. 首次离开安全位自动找零、启动被拒\n");
    Boot();
    g_loader_axis.zeroed = false;
    Yaw_Axis()->zeroed = false;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_zero_req_cnt[0] == 1) && (g_zero_req_cnt[2] == 1), "首次离开安全位应对未找零轴找零");
    CHECK(g_zero_req_cnt[1] == 0, "已找零的轴不应重复找零");
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_zero_req_cnt[0] == 1) && (g_zero_req_cnt[2] == 1), "第二次离开安全位不应再找零");

    /* 上电拉力高(疑似扣住重启)时启动单发 -> 被拒并留原因 */
    Boot();
    g_force_n = 120.0f;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK(((Dart_Fsm_Get()->last_start_deny & START_DENY_ENERGY_STORED) != 0U) &&
          (Dart_Fsm_Get()->step == SHOT_IDLE), "疑似扣住重启时启动应被拒");

    /* 卸力确认后可正常推进到 ARMED */
    Do_Unload();
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "卸力确认后应能进入待发");

    /* 平时滑台在顶(拉力低)：上电直接就能推进到 ARMED，不需先长按 3 秒 */
    Boot();
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "上电未扣住时应直接能进入待发");
}

#if DART_TUNE_ENABLE
static void Check_Tune(void)
{
    printf("6. 调参接口(状态机侧)\n");
    Boot();
    g_dart_tune.axis = TUNE_AXIS_YAW;
    g_dart_tune.jog_rpm = 300.0f;
    g_dart_tune.jog_out_max = 2000.0f;
    g_dart_tune.jog_ms = 5000U;
    g_dart_tune.cmd = TUNE_CMD_JOG;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_dart_tune.cmd == 0U) && (g_dart_tune.cmd_ok == 0U) &&
          ((g_dart_tune.deny & TUNE_DENY_NOT_MANUAL) != 0U) && (g_dart_tune.active == 0U),
          "非手动模式命令应被拒并清零");

    g_dart_tune.cmd = TUNE_CMD_JOG;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_dart_tune.active == 1U) && (g_dart_tune.cmd_ok == 1U) &&
          (Yaw_Axis()->status == MECH_AXIS_TUNE_SPEED) && (Yaw_Axis()->tune_speed == 300.0f),
          "手动模式下点动应接管 Yaw");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_DOWN, 10U);
    CHECK((g_dart_tune.active == 0U) && (Yaw_Axis()->status == MECH_AXIS_HOLD),
          "拨轮下拨应退出调参并原地保持");

    g_dart_tune.cmd = TUNE_CMD_JOG;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_dart_tune.active == 0U) && (g_dart_tune.job == 0U), "拨回安全位应退出调参");

    /* 上膛：拉力高(疑似扣住重启)时拒绝调上膛 */
    Boot();
    g_force_n = 120.0f;
    g_dart_tune.axis = TUNE_AXIS_LOADER;
    g_dart_tune.cmd = TUNE_CMD_JOG;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(((g_dart_tune.deny & TUNE_DENY_ENERGY) != 0U) && (g_dart_tune.active == 0U),
          "疑似扣住重启时不允许调上膛");
    g_dart_tune.axis = TUNE_AXIS_YAW;
    g_dart_tune.par[TUNE_AXIS_YAW].spd_kp = 500.0f;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 2U);
    CHECK((g_dart_tune.par[TUNE_AXIS_YAW].spd_kp == 100.0f) && (Yaw_Axis()->spd_pid.kp == 100.0f) &&
          (g_dart_tune.par_clamped > 0U), "非手动模式参数也截断下发");
    g_dart_tune.par[TUNE_AXIS_YAW].spd_kp = YAW_SPD_KP;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 1U);
}
#else
/* 训练、比赛档：写调参命令不应接管任何轴 */
static void Check_Tune(void)
{
    printf("6. 调参接口关闭(训练/比赛档)\n");
    Boot();
    g_dart_tune.axis = TUNE_AXIS_YAW;
    g_dart_tune.jog_rpm = 300.0f;
    g_dart_tune.jog_out_max = 2000.0f;
    g_dart_tune.jog_ms = 5000U;
    g_dart_tune.cmd = TUNE_CMD_JOG;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 1U);
    CHECK((g_dart_tune.active == 0U) && (Yaw_Axis()->status != MECH_AXIS_TUNE_SPEED),
          "调参接口关闭时点动命令不应生效");
    g_dart_tune.cmd = TUNE_CMD_NONE;
}
#endif

static void Check_Single_Side(void)
{
    printf("7. 上膛单侧离线(策略 A)\n");

    /* 7a 下拉途中 R 离线：中止流程，原地保持，超时后自动单侧回退 */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_LOAD_DOWN);
    g_single_side = true;
    g_single_side_tick = s_now;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->step == SHOT_ABORTED, "单侧离线应中止流程");
    CHECK(!Dart_Fsm_Get()->retreat_active, "保持时限内不应回退");
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, LOADER_SINGLE_HOLD_MAX_MS);
    CHECK(Dart_Fsm_Get()->retreat_active, "超过保持时限应自动回退");
    CHECK(g_loader_last_speed == LOADER_SPEED_RETREAT_SINGLE, "单侧回退应使用单侧限速");
    CHECK(Dart_Fsm_Get()->step == SHOT_ABORTED, "回退期间拨轮上拨不应恢复流程");
    g_auto_arrive = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(!Dart_Fsm_Get()->retreat_active && Dart_Fsm_Get()->output_enabled,
          "非安全位回退完成后应原地保持，不清零输出");

    /* 7b 单侧离线时拨到 SAFE：立即单侧回退 */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_LOAD_DOWN);
    g_single_side = true;
    g_single_side_tick = s_now;
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->retreat_active && (g_loader_last_speed == LOADER_SPEED_RETREAT_SINGLE),
          "单侧离线进入 SAFE 应立即单侧回退");
}

static void Check_Force_Hooks(void)
{
#if (DART_DEGRADE_ENABLE == 0)
    int guard;
#endif

    printf("8. 力闭环钩子：F小记录、释放前冻结、失败中止\n");
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_ARMED);
    CHECK(g_force_small_cnt == 1, "LOAD_PREP 完成时应记录一次 F小");
    g_auto_arrive = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_force_freeze_cnt == 1) && (g_trigger_release_cnt >= 1), "释放时应先冻结力环");

#if (DART_DEGRADE_ENABLE == 0)

    /* AIM_TENSION 中力环失败：中止并报 FAULT_FORCE_LOOP，不进入 ARMED */
    Boot();
    Do_Unload();
    g_force_failed = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->step != SHOT_ABORTED); guard++) {
        Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    }
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) && (Dart_Fsm_Get()->abort_step == SHOT_AIM_TENSION),
          "力环失败应在 AIM_TENSION 中止");
    CHECK((g_fault_mask & (1UL << FAULT_FORCE_LOOP)) != 0U, "力环失败应报 FAULT_FORCE_LOOP");
    CHECK(g_force_cancel_cnt >= 1, "中止时应取消力环");

    /* ARMED 中力环重调失败：中止，恢复入口为 AIM_TENSION */
    Boot();
    Do_Unload();
    Run_Shot_Until(SHOT_ARMED);
    g_force_failed = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) && (Dart_Fsm_Get()->abort_step == SHOT_AIM_TENSION),
          "待发中力环失败应中止，恢复重新调力");
    CHECK(g_force_freeze_cnt == 0, "未释放不应冻结力环");
#endif
}

/* 手动模式 S2 中拨轮下拨，把下一发轮换到 n */
static void Set_Shot(uint8_t n)
{
    int guard;

    for (guard = 0; (guard < 8) && (Dart_Fsm_Get()->shot_no != n); guard++) {
        Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_DOWN, 10U);
    }
}

/* 步骤序列是否与期望完全一致 */
static bool Trace_Is(const shot_step_e *expect, int n)
{
    int i;

    if (g_step_log_n != n) {
        return false;
    }
    for (i = 0; i < n; i++) {
        if (g_step_log[i] != expect[i]) {
            return false;
        }
    }
    return true;
}

static void Check_Feed_Flow(void)
{
    static const shot_step_e s_flow1[] = {
        SHOT_LOAD_PREP, SHOT_LOAD_MID, SHOT_LOAD_DOWN, SHOT_LOCK, SHOT_LOAD_RETURN,
        SHOT_AIM_TENSION, SHOT_ARMED,
    };
    static const shot_step_e s_flow2[] = {
        SHOT_LOAD_PREP, SHOT_FEED_LOWER, SHOT_HOOK_PASS, SHOT_HOOK_BACK, SHOT_FEED_RAISE,
        SHOT_LOAD_MID, SHOT_LOAD_DOWN, SHOT_LOCK, SHOT_LOAD_RETURN, SHOT_AIM_TENSION, SHOT_ARMED,
    };

    printf("9. 送镖勾镖流程与储弹放行(剪叉槽预装=%d)\n", DART_FEED_SLOT_PRELOAD);
    Boot();
    Do_Unload();
    g_step_log_n = 0;
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Trace_Is(s_flow1, (int)(sizeof(s_flow1) / sizeof(s_flow1[0]))), "第 1 发不应经过送镖勾镖段");
    CHECK(g_feeder_act_cnt[FEEDER_ACT_LOWER] == 0, "第 1 发不应降剪叉");
    CHECK(g_feeder_act_cnt[FEEDER_ACT_DROP] == ((DART_FEED_SLOT_PRELOAD != 0) ? 0 : 1),
          "第 1 发放行次数应符合预装设置");

    Boot();
    Do_Unload();
    Set_Shot(2U);
    g_step_log_n = 0;
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Trace_Is(s_flow2, (int)(sizeof(s_flow2) / sizeof(s_flow2[0]))),
          "第 2 发应按 降剪叉->越过->回勾->升剪叉->下拉 顺序");
    CHECK((g_feeder_act_cnt[FEEDER_ACT_LOWER] == 1) && (g_feeder_act_cnt[FEEDER_ACT_RAISE] == 1),
          "第 2 发剪叉应降、升各一次");
    CHECK(g_feeder_act_cnt[FEEDER_ACT_DROP] == 1, "第 2 发下拉时应放行一枚");
    CHECK(Dart_Fsm_Get()->drop_shot == 2U, "应记下第 2 发已放行");

    Boot();
    Do_Unload();
    Set_Shot(4U);
    g_step_log_n = 0;
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Trace_Is(s_flow2, (int)(sizeof(s_flow2) / sizeof(s_flow2[0]))), "第 4 发同样送镖勾镖");
    CHECK(g_feeder_act_cnt[FEEDER_ACT_DROP] == 0, "第 4 发储弹已空，不应放行");
}

static void Check_Feed_Abort(void)
{
    printf("10. 勾镖段/储弹放行中止后的恢复\n");

    /* 10a 回勾时中止：S2 上恢复被拒；S2 下确认后从剪叉升起继续，不重新降剪叉 */
    Boot();
    Do_Unload();
    Set_Shot(2U);
    Run_Shot_Until(SHOT_HOOK_BACK);
    CHECK(Dart_Fsm_Get()->step == SHOT_HOOK_BACK, "应停在 HOOK_BACK");
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_DOWN, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) && (Dart_Fsm_Get()->abort_step == SHOT_HOOK_BACK),
          "回勾时拨轮下拨应中止");
    g_auto_arrive = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) &&
          ((Dart_Fsm_Get()->last_start_deny & START_DENY_FEED_BROKEN) != 0U),
          "勾镖段中止后未确认的恢复应被拒");
    g_feeder_instant = false;
    Tick(RC_LEVER_MID, RC_LEVER_DOWN, RC_WHEEL_EVT_UP, 10U);
    CHECK(Dart_Fsm_Get()->step == SHOT_FEED_RAISE, "确认后应从剪叉升起继续");
    CHECK((g_feeder_act_cnt[FEEDER_ACT_LOWER] == 1) && (g_feeder_act_cnt[FEEDER_ACT_RAISE] == 1),
          "确认恢复不应重新降剪叉");

    /* 10b 下拉时放行被中止：恢复须确认，确认后不再放行第二枚 */
    Boot();
    Do_Unload();
    Set_Shot(2U);
    Run_Shot_Until(SHOT_FEED_RAISE);
    g_auto_arrive = true;
    g_feeder_instant = false;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_LOAD_MID) && (g_feeder == FEEDER_RUNNING) &&
          (g_feeder_act_cnt[FEEDER_ACT_DROP] == 1), "进入 LOAD_MID 应并行放行");
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_DOWN, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) && (g_feeder == FEEDER_ABORTED), "放行中中止");
    g_feeder_instant = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) &&
          ((Dart_Fsm_Get()->last_start_deny & START_DENY_FEED_BROKEN) != 0U),
          "放行被中止后未确认的恢复应被拒");
    Tick(RC_LEVER_MID, RC_LEVER_DOWN, RC_WHEEL_EVT_UP, 10U);
    CHECK(Dart_Fsm_Get()->step != SHOT_ABORTED, "确认后应恢复");
    CHECK(g_feeder_act_cnt[FEEDER_ACT_DROP] == 1, "同一发恢复后不应再放行");

    /* 10c 下拉中 SAFE 回退后从 LOAD_MID 重入：不重复放行 */
    Boot();
    Do_Unload();
    Set_Shot(2U);
    Run_Shot_Until(SHOT_LOAD_DOWN);
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->retreat_active && (Dart_Fsm_Get()->abort_step == SHOT_LOAD_MID),
          "下拉中进入 SAFE 应回退，恢复入口 LOAD_MID");
    g_auto_arrive = true;
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK(Dart_Fsm_Get()->step != SHOT_ABORTED, "回退后应可恢复");
    CHECK(g_feeder_act_cnt[FEEDER_ACT_DROP] == 1, "重入 LOAD_MID 不应再放行");
}

static void Check_Vision_Aim(void)
{
    uint32_t mask;

    printf("11. 视觉精瞄：等待收敛、失败处理(降级=%d)、目标变化重瞄\n", (int)DART_DEGRADE_ENABLE);
    Boot();
    Do_Unload();
    g_aim_wanted = true;
    Run_Shot_Until(SHOT_AIM_TENSION);
    CHECK(g_aim_state == YAW_AIM_RUN, "需要视觉时进入 AIM 应开始精瞄");
    g_auto_arrive = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->step == SHOT_AIM_TENSION, "精瞄未收敛不应进入 ARMED");
    g_aim_state = YAW_AIM_DONE;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "精瞄收敛后应进入 ARMED");

    g_aim_epoch++;
    mask = (uint32_t)g_yaw_req_cnt;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_AIM_TENSION) && ((uint32_t)g_yaw_req_cnt == mask + 1U),
          "待发中裁判目标变化应重新瞄准");

    Boot();
    Do_Unload();
    g_aim_wanted = true;
    Run_Shot_Until(SHOT_AIM_TENSION);
    g_auto_arrive = true;
    g_aim_state = YAW_AIM_FAIL;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
#if DART_DEGRADE_ENABLE
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "降级：精瞄失败应改用预设角继续");
    CHECK((Dart_Fsm_Get()->degrade_mask & DART_DEGRADE_VISION) != 0U, "降级位应记录视觉");
    CHECK(g_yaw_req_cnt == 2, "降级应重新请求预设角");
    CHECK((g_fault_mask & (1UL << FAULT_VISION_AIM)) == 0U, "降级不应报故障");
#else
    CHECK((Dart_Fsm_Get()->step == SHOT_ABORTED) && (Dart_Fsm_Get()->abort_step == SHOT_AIM_TENSION),
          "非降级：精瞄失败应中止");
    CHECK((g_fault_mask & (1UL << FAULT_VISION_AIM)) != 0U, "非降级：应报 FAULT_VISION_AIM");
#endif
}

#if DART_DEGRADE_ENABLE
static void Check_Force_Degrade(void)
{
    printf("12. 力环失败降级为位置表\n");
    Boot();
    Do_Unload();
    g_force_failed = true;
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "AIM 中力环失败应降级后进入 ARMED");
    CHECK(g_force_fallback_cnt == 1, "应降级一次");
    CHECK((Dart_Fsm_Get()->degrade_mask & DART_DEGRADE_FORCE) != 0U, "降级位应记录力环");
    CHECK((g_fault_mask & (1UL << FAULT_FORCE_LOOP)) == 0U, "降级不应报故障");

    g_auto_arrive = true;
    g_force_failed = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((Dart_Fsm_Get()->step == SHOT_AIM_TENSION) && (g_force_fallback_cnt == 2),
          "ARMED 中力环失败应降级并回 AIM 等位置到位");
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "位置到位后应重新 ARMED");
}
#endif

static void Check_Park(void)
{
    printf("13. 收机：S2 下拨轮上，变力和 Yaw 回零点附近，未确认释放/未找零时拒绝\n");
    Boot();
    Do_Unload();
    Tension_Axis()->home_pos = TENSION_ZERO_BACKOFF;
    Tension_Axis()->status = MECH_AXIS_HOLD;
    Tension_Axis()->target = 1234567;
    Yaw_Axis()->home_pos = 368640;
    Yaw_Axis()->status = MECH_AXIS_HOLD;
    Yaw_Axis()->target = 3280896;
    Tick(RC_LEVER_UP, RC_LEVER_DOWN, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_DOWN, RC_WHEEL_EVT_UP, 10U);
    CHECK((Tension_Axis()->status == MECH_AXIS_MOVING) && (Tension_Axis()->target == TENSION_ZERO_BACKOFF),
          "已释放时收机应让变力去找零回退位");
    CHECK((Yaw_Axis()->status == MECH_AXIS_MOVING) && (Yaw_Axis()->target == 368640),
          "收机应让 Yaw 去找零回退位");
    CHECK((g_park_log_n == 1) && (g_park_last == 1), "收机执行应记日志 arg=1");
    CHECK(g_feeder == FEEDER_IDLE, "收机同时供弹舵机回初始位");

    Boot();     /* 疑似扣住重启(拉力高)时收机应被拒 */
    g_force_n = 120.0f;
    Tension_Axis()->home_pos = TENSION_ZERO_BACKOFF;
    Tension_Axis()->status = MECH_AXIS_HOLD;
    Tension_Axis()->target = 1234567;
    Yaw_Axis()->home_pos = 368640;
    Yaw_Axis()->status = MECH_AXIS_HOLD;
    Yaw_Axis()->target = 3280896;
    Tick(RC_LEVER_UP, RC_LEVER_DOWN, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_DOWN, RC_WHEEL_EVT_UP, 10U);
    CHECK(Tension_Axis()->target == 1234567, "疑似扣住时收机不应动变力");
    CHECK(Yaw_Axis()->target == 3280896, "收机被拒时 Yaw 也不应动");
    CHECK((g_park_log_n == 1) && (g_park_last == 0), "收机被拒应记日志 arg=0");

    Boot();
    Do_Unload();
    Tension_Axis()->status = MECH_AXIS_HOLD;
    Tension_Axis()->zeroed = false;
    Tension_Axis()->target = 1234567;
    Yaw_Axis()->home_pos = 368640;
    Yaw_Axis()->status = MECH_AXIS_HOLD;
    Yaw_Axis()->target = 3280896;
    Tick(RC_LEVER_UP, RC_LEVER_DOWN, RC_WHEEL_EVT_UP, 10U);
    CHECK((Tension_Axis()->target == 1234567) && (g_park_last == 0), "变力未找零时收机应拒绝");
    CHECK(Yaw_Axis()->target == 3280896, "变力未找零时 Yaw 也不应动");

    Boot();
    Do_Unload();
    Tension_Axis()->home_pos = TENSION_ZERO_BACKOFF;
    Tension_Axis()->status = MECH_AXIS_HOLD;
    Yaw_Axis()->status = MECH_AXIS_HOLD;
    Yaw_Axis()->zeroed = false;
    Yaw_Axis()->target = 3280896;
    Tick(RC_LEVER_UP, RC_LEVER_DOWN, RC_WHEEL_EVT_UP, 10U);
    CHECK((Tension_Axis()->target == TENSION_ZERO_BACKOFF) && (Yaw_Axis()->target == 3280896) &&
          (g_park_last == 0), "Yaw 未找零时变力照常回，日志记 0");
}

static void Check_Auto_Preset(void)
{
    printf("14. 开控找零后变力自动去记忆点(下一发预设)\n");
    Boot();
    g_preset_valid = true;
    Tension_Axis()->zeroed = false;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_zero_req_cnt[1] == 1, "前提：首次离开安全位变力找零");
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_preset_req_n == 0, "找零未完成不应去记忆点");
    Tension_Axis()->zeroed = true;
    Tension_Axis()->status = MECH_AXIS_MOVING;          /* 找零后回 home 途中 */
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_preset_req_n == 0, "回 home 途中不应去记忆点");
    Tension_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_preset_req_n == 1) && (g_preset_last_shot == 1U), "找零到位后应去第 1 发记忆点");
    CHECK((g_preset_log_n == 1) && (g_preset_log_last == 1), "去记忆点应记日志 arg=1");
    Tension_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_preset_req_n == 1, "每次上电只自动去一次");

    /* 预设表从未设置(无 Flash 记录、屏未写)：不动，记日志 arg=0 */
    Boot();
    Tension_Axis()->zeroed = false;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tension_Axis()->zeroed = true;
    Tension_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_preset_req_n == 0) && (g_preset_log_n == 1) && (g_preset_log_last == 0),
          "无预设表时不去记忆点并记日志 arg=0");

    /* 变力本来就已找零(未重新找零)：不自动去 */
    Boot();
    g_preset_valid = true;
    Tension_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_preset_req_n == 0, "未经本次找零不自动去记忆点");

    /* 调参接管期间等待，退出后再去 */
    Boot();
    g_preset_valid = true;
    Tension_Axis()->zeroed = false;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tension_Axis()->zeroed = true;
    Tension_Axis()->status = MECH_AXIS_ARRIVED;
    g_dart_tune.enable = 1U;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_preset_req_n == 0, "调参接管期间不自动去记忆点");
    g_dart_tune.enable = 0U;
    Tension_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_preset_req_n == 1, "退出调参后应去记忆点");

    /* Yaw 同理，且两轴互不等待 */
    Boot();
    g_preset_valid = true;
    Tension_Axis()->zeroed = false;
    Yaw_Axis()->zeroed = false;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_zero_req_cnt[2] == 1) && (g_yaw_preset_n == 0), "Yaw 找零未完成不应去记忆点");
    Yaw_Axis()->zeroed = true;
    Yaw_Axis()->status = MECH_AXIS_MOVING;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_yaw_preset_n == 0, "Yaw 回 home 途中不应去记忆点");
    Yaw_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_yaw_preset_n == 1) && (g_yaw_preset_shot == 1U) && (g_preset_req_n == 0),
          "Yaw 找零到位后去第 1 发记忆点，不等变力");
    Yaw_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_DOWN, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK(g_yaw_preset_n == 1, "Yaw 每次上电只自动去一次");

    Boot();
    Yaw_Axis()->zeroed = false;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Yaw_Axis()->zeroed = true;
    Yaw_Axis()->status = MECH_AXIS_ARRIVED;
    Tick(RC_LEVER_UP, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_yaw_preset_n == 0) && (g_preset_log_n == 1) && (g_preset_log_last == 0),
          "Yaw 无预设表时不动并记日志 arg=0");
}

static void Check_Hook_Force(void)
{
    printf("15. 开机免 3 秒 + 高拉力兜底防误开(测力失效直接放行)\n");
    /* 15a 滑台在顶(拉力低)：上电手动单拨直接打开，反复开关不卡顿 */
    Boot();
    g_force_n = 50.0f;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger == TRIGGER_RELEASED) && (g_trigger_release_cnt == 1),
          "拉力低时单拨应直接打开撒放器");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger == TRIGGER_LOCKED) && (Dart_Fsm_Get()->energy == ENERGY_RELEASED),
          "上膛在顶手动锁止应保持 RELEASED");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger == TRIGGER_RELEASED) && (g_trigger_release_cnt == 2),
          "锁止后再次单拨应直接再次打开");

    /* 15b 带储能意外重启(拉力 >= 90N)：单拨不开，需双拨走卸力；半自动被拒 */
    Boot();
    g_force_n = HOOK_FORCE_MIN_N;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger_release_cnt == 0) && (Dart_Fsm_Get()->unload_step == UNLOAD_IDLE),
          "拉力 >= 90N 时单拨不得直接打开");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 500U);
    CHECK((Dart_Fsm_Get()->unload_step == UNLOAD_CATCH) && (g_trigger_release_cnt == 0),
          "拉力 >= 90N 时双拨应走卸力流程");

    /* 15c 测力无效或样本过期：自动退化放行，不卡启动与开锁 */
    Boot();
    g_force_n = 150.0f;
    g_force_valid = false;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger == TRIGGER_RELEASED) && (g_trigger_release_cnt == 1),
          "测力无效时单拨应直接放行打开");
    Boot();
    g_force_n = 150.0f;
    g_force_valid = false;
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "测力无效时半自动应直接放行启动");
    Boot();
    g_force_n = 150.0f;
    s_now += 100000U;
    g_force_stamp = 1000U;
    g_force_fixed = true;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger == TRIGGER_RELEASED) && (g_trigger_release_cnt == 1),
          "测力样本过期时单拨应直接放行打开");
    g_force_fixed = false;

    /* 15f 两路差超限(160/140 N)：仍按均值拦截，双拨走卸力 */
    Boot();
    g_force_n = 150.0f;
    g_force_diff_n = 20.0f;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger_release_cnt == 0) && (Dart_Fsm_Get()->step == SHOT_IDLE) &&
          ((Dart_Fsm_Get()->last_start_deny & START_DENY_ENERGY_STORED) != 0U),
          "两路差大且扣住时半自动启动应被拒、不开锁");
    Boot();
    g_force_n = 150.0f;
    g_force_diff_n = 20.0f;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger_release_cnt == 0) && (Dart_Fsm_Get()->unload_step == UNLOAD_IDLE),
          "两路差大且扣住时单拨不得打开");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 500U);
    CHECK((Dart_Fsm_Get()->unload_step == UNLOAD_CATCH) && (g_trigger_release_cnt == 0),
          "两路差大且扣住时双拨应走卸力");
    /* 差大但没扣住：不多拦 */
    Boot();
    g_force_n = 70.0f;
    g_force_diff_n = 20.0f;
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "两路差大但没扣住时应能正常启动");
    /* 待发后两路差大：不影响发射 */
    g_force_n = 150.0f;
    g_force_diff_n = 20.0f;
    Run_Shot_Until(SHOT_FIRING);
    CHECK(Dart_Fsm_Get()->step == SHOT_FIRING, "待发时两路差大不应影响发射");

    /* 15g 上电时测力就全断：分不清扣没扣，单拨不开锁，双拨走卸力 */
    Boot_Force(150.0f, false);
    CHECK(!Dart_Fsm_Get()->hook_ok, "测力全断时不应证实没扣着");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK(g_trigger_release_cnt == 0, "扣着重启且测力全断时单拨不得打开");
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 500U);
    CHECK((Dart_Fsm_Get()->unload_step == UNLOAD_CATCH) && (g_trigger_release_cnt == 0),
          "测力全断时双拨应先顶住再开锁");
    /* 半自动：首拨只提示，连拨不算，隔 1~10 s 再拨才启动，之后不再问 */
    Boot_Force(50.0f, false);
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger_release_cnt == 0) && (Dart_Fsm_Get()->last_start_deny == START_DENY_HOOK_ASK),
          "测力全断时首拨应被拦并给原因");
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 300U);
    CHECK(g_trigger_release_cnt == 0, "快速连拨不算确认");
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, HOOK_CONFIRM_MAX_MS + 100U);
    CHECK(g_trigger_release_cnt == 0, "超过有效期应重新问");
    g_auto_arrive = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 1500U);
    Run_Shot_Until(SHOT_ARMED);
    CHECK((Dart_Fsm_Get()->step == SHOT_ARMED) && Dart_Fsm_Get()->hook_ok, "看过再拨应能启动");
    /* 只断一路：用剩下一路照常判断 */
    Boot_Force(150.0f, true);
    g_force_ch2_dead = true;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger_release_cnt == 0) &&
          ((Dart_Fsm_Get()->last_start_deny & START_DENY_ENERGY_STORED) != 0U), "断一路且扣住时应被拒");
    g_force_n = 50.0f;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_NONE, HOOK_CLEAR_HOLD_MS);
    Run_Shot_Until(SHOT_ARMED);
    CHECK(Dart_Fsm_Get()->step == SHOT_ARMED, "断一路但没扣住时应正常启动");
    /* 一路脱落读 0、另一路 150：均值 75 低于门限，仍应拦 */
    Boot_Force(75.0f, true);
    g_force_diff_n = 150.0f;
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK(g_trigger_release_cnt == 0, "一路读 0 时应按另一路拦住");
    /* 读数接近 0：不能当成没扣着 */
    Boot_Force(3.0f, true);
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    CHECK((g_trigger_release_cnt == 0) && !Dart_Fsm_Get()->hook_ok, "读数接近 0 时单拨不得打开");

    /* 15d LOCK 中止置 UNKNOWN 后若拉力低且在顶：单拨直接打开，下周期推定 RELEASED */
    Boot();
    g_trigger_lock_instant = false;
    Run_Shot_Until(SHOT_LOCK);
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_DOWN, 10U);
    CHECK(Dart_Fsm_Get()->energy == ENERGY_UNKNOWN, "LOCK 中止后应为 UNKNOWN");
    g_auto_arrive = true;
    g_loader_pos = LOADER_AT_UP;
    g_force_n = 50.0f;
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_UP, 10U);
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK((g_trigger == TRIGGER_RELEASED) && (Dart_Fsm_Get()->energy == ENERGY_RELEASED),
          "UNKNOWN 且在顶拉力低时单拨应直接打开并恢复 RELEASED");

    /* 15e UNKNOWN 且测力无效：走双拨卸力，不死锁 */
    Boot();
    g_trigger_lock_instant = false;
    Run_Shot_Until(SHOT_LOCK);
    Tick(RC_LEVER_MID, RC_LEVER_UP, RC_WHEEL_EVT_DOWN, 10U);
    g_auto_arrive = true;
    g_loader_pos = LOADER_AT_UP;
    g_force_valid = false;
    Do_Unload();
    CHECK(Dart_Fsm_Get()->energy == ENERGY_RELEASED, "UNKNOWN 且测力无效时仍可双拨卸力恢复");
}

static void Check_Retreat_Locked(void)
{
    printf("16. 撒放器关着(可能没扣住)时进入 SAFE 也先送回\n");
    Boot();
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    g_auto_arrive = false;
    g_loader_pos = LOADER_AT_MID;
    CHECK(g_trigger == TRIGGER_LOCKED, "前提：上电撒放器为锁止");
    g_rc.online = false;
    s_now += 10U;
    Dart_Fsm_Step(s_now);
    CHECK(Dart_Fsm_Get()->retreat_active && Dart_Fsm_Get()->output_enabled &&
          (g_loader_last_speed == LOADER_SPEED_RETREAT), "点动拉下后关控应限速送回");
    CHECK(g_trigger_release_cnt == 0, "送回时不得打开撒放器");
    g_auto_arrive = true;
    s_now += 10U;
    Dart_Fsm_Step(s_now);
    CHECK(!Dart_Fsm_Get()->retreat_active && !Dart_Fsm_Get()->output_enabled, "到顶后应断输出");
    /* 上膛本就在顶：直接断输出 */
    Boot();
    Tick(RC_LEVER_UP, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_DOWN, RC_LEVER_UP, RC_WHEEL_EVT_NONE, 10U);
    CHECK(!Dart_Fsm_Get()->retreat_active && !Dart_Fsm_Get()->output_enabled, "在顶时应直接断输出");
}

/* 连发：待发后释放，走到下一次待发或流程结束 */
static void Batch_Fire(void)
{
    int guard;

    Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_UP, 10U);
    for (guard = 0; (guard < 80) && (Dart_Fsm_Get()->step != SHOT_IDLE) &&
         ((guard == 0) || (Dart_Fsm_Get()->step != SHOT_ARMED)); guard++) {
        Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 1000U);
    }
}

static void Check_Batch_Open(void)
{
    int guard;
    int i;

    printf("17. 连发时前三发打完撒放器保持打开\n");
    Boot();
    Do_Unload();
    Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_UP, 10U);
    for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->step != SHOT_ARMED); guard++) {
        Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    }
    g_trigger_lock_cnt = 0;
    for (i = 1; i <= 3; i++) {
        Batch_Fire();
        CHECK((Dart_Fsm_Get()->step == SHOT_ARMED) && (Dart_Fsm_Get()->shot_no == (uint8_t)(i + 1)) &&
              (g_trigger == TRIGGER_LOCKED), "应自动走到下一发待发且已锁止");
        CHECK(g_trigger_lock_cnt == i, "每发只应在下拉到底时锁止一次");
    }
    Batch_Fire();
    CHECK((Dart_Fsm_Get()->step == SHOT_IDLE) && (g_trigger == TRIGGER_LOCKED) &&
          (g_trigger_lock_cnt == 4) && !Dart_Fsm_Get()->batch_active, "第 4 发打完应关上并结束");

    /* 下一发启动被拒：连发结束，撒放器关上 */
    Boot();
    Do_Unload();
    Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_UP, 10U);
    for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->step != SHOT_ARMED); guard++) {
        Tick(RC_LEVER_MID, RC_LEVER_MID, RC_WHEEL_EVT_NONE, 10U);
    }
    g_fault_mask = 1U;
    Batch_Fire();
    CHECK((Dart_Fsm_Get()->step == SHOT_IDLE) && (g_trigger == TRIGGER_LOCKED) &&
          !Dart_Fsm_Get()->batch_active, "下一发被拒时应关上撒放器");
}

#ifdef HOST_FEEDER_UNCAL
static void Check_Manual_Load(void)
{
    int i;
    int s2;

    printf("供弹未标定：人工装镖，反复单发\n");
    for (s2 = 0; s2 < 2; s2++) {
        rc_lever_e lever = (s2 == 0) ? RC_LEVER_UP : RC_LEVER_MID;

        Boot();
        Do_Unload();
        for (i = 1; i <= 6; i++) {
            int guard;
            int released = g_trigger_release_cnt;

            g_auto_arrive = true;
            Tick(RC_LEVER_MID, lever, RC_WHEEL_EVT_UP, 10U);
            for (guard = 0; (guard < 50) && (Dart_Fsm_Get()->step != SHOT_ARMED); guard++) {
                Tick(RC_LEVER_MID, lever, RC_WHEEL_EVT_NONE, 10U);
            }
            CHECK((Dart_Fsm_Get()->step == SHOT_ARMED) && (g_trigger == TRIGGER_LOCKED), "每发都应能走到待发");
            released = g_trigger_release_cnt;
            for (guard = 0; guard < 20; guard++) {
                Tick(RC_LEVER_MID, lever, RC_WHEEL_EVT_NONE, 1000U);
            }
            CHECK(g_trigger_release_cnt == released, "待发时没有操作不应释放");
            Tick(RC_LEVER_MID, lever, RC_WHEEL_EVT_UP, 10U);
            CHECK(g_trigger_release_cnt == released + 1, "操作手再拨一次才释放");
            for (guard = 0; guard < 20; guard++) {
                Tick(RC_LEVER_MID, lever, RC_WHEEL_EVT_NONE, 1000U);
            }
            CHECK((Dart_Fsm_Get()->step == SHOT_IDLE) && !Dart_Fsm_Get()->batch_active,
                  "打完应停在空闲，不自动准备下一发");
            CHECK((Dart_Fsm_Get()->shot_no == 1U) && (Dart_Fsm_Get()->shots_released == (uint32_t)i),
                  "发序保持第 1 发，已发数累加");
            /* 拨到安全档装镖再回来 */
            Tick(RC_LEVER_DOWN, lever, RC_WHEEL_EVT_NONE, 1000U);
        }
        CHECK((g_feeder_act_cnt[FEEDER_ACT_LOWER] == 0) && (g_feeder_act_cnt[FEEDER_ACT_DROP] == 0),
              "不应有任何供弹动作");
    }
}
#endif

int main(void)
{
#ifdef HOST_FEEDER_UNCAL
    Check_Manual_Load();
    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
#endif
    Check_Mode_Mapping();
    Check_Unload();
    Check_Retreat();
    Check_Direct_Release();
    Check_Auto_Zero_And_Deny();
    Check_Tune();
    Check_Single_Side();
    Check_Force_Hooks();
    Check_Feed_Flow();
    Check_Feed_Abort();
    Check_Vision_Aim();
    Check_Park();
    Check_Auto_Preset();
    Check_Hook_Force();
    Check_Retreat_Locked();
    Check_Batch_Open();
#if DART_DEGRADE_ENABLE
    Check_Force_Degrade();
#endif
    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
