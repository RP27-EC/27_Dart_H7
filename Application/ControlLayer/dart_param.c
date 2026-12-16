/**
 ******************************************************************************
 * @file    dart_param.c
 * @author  RobotPilots 镖架电控
 * @brief   Flash 参数保存实现
 * @version V1.6
 * @date    2026-11-29
 ******************************************************************************
 * @attention
 *  载荷结构变化时必须递增 DART_PARAM_VERSION，旧记录随即失效(用默认值)；
 *  V4 例外地兼容载入 V3、V2 记录中已有的部分。
 *  掉电发生在写一半时，该槽 CRC 不对被跳过，读到的是上一条有效记录。
 *  s_stored 始终等于 Flash 中最新记录的载荷(无记录时为上电默认值)：
 *  手动保存用 RAM 中的测力/力闭环参数更新它；自动保存只改其中的计数，
 *  所以 RAM 中未保存的调参不会被自动保存带进 Flash。
 *
 * Copyright 2026 RobotPilots
 *
 * 修改日志：
 *  V1.0 2026-11-16 测力标定与力闭环配置
 *  V1.2 2026-11-17 增加累计测试次数与自动保存，布局版本 3，兼容载入 V2
 *  V1.4 2026-11-28 看门狗超时短于擦扇区停顿时禁止写 Flash；比赛配置不自动保存计数
 *  V1.6 2026-11-29 加入 Yaw/变力每发预设表，布局版本 4，兼容载入 V3/V2；
 *                  串口屏保存入口 Dart_Param_Request_Save
 *  V1.7 2026-12-16 布局版本 5：Yaw 预设改为丝杠 mm；载入 V4 时只有 Yaw 用默认值
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "dart_param.h"
#include "param_record.h"
#include "drv_flash.h"
#include "loadcell.h"
#include "tension.h"
#include "yaw.h"
#include "tf_log.h"
#include "dart_app.h"
#include <string.h>

/* Private macro -------------------------------------------------------------*/
#define DART_PARAM_SLOT_NUM   (DRV_FLASH_PARAM_SIZE / PARAM_SLOT_SIZE)  /* 512 槽 */
#define DART_PARAM_VERSION_V4 (4U)                                      /* 布局同 V5，Yaw 为 deg */
#define DART_PARAM_VERSION_V3 (3U)                                      /* 无预设表 */
#define DART_PARAM_VERSION_V2 (2U)                                      /* 另缺计数 */
#define DART_PARAM_YAW_ABS_MAX_MM (360.0f)   /* 预设位置粗检上限 mm */

/* Private types -------------------------------------------------------------*/
/**
 * @brief  V2 载荷(只用于兼容载入)
 */
typedef struct {
    loadcell_param_t lc;     /* 测力标定与反馈来源 */
    force_cfg_t      force;  /* 力闭环配置 */
} dart_param_payload_v2_t;

/**
 * @brief  V3 载荷(只用于兼容载入)
 */
typedef struct {
    loadcell_param_t lc;         /* 测力标定与反馈来源 */
    force_cfg_t      force;      /* 力闭环配置 */
    uint32_t         shot_total; /* 累计释放次数 */
} dart_param_payload_v3_t;

/**
 * @brief  每发预设表(V4 新增，V5 起 Yaw 由 deg 改 mm)
 */
typedef struct {
    float   yaw_mm[DART_SHOT_MAX];  /* 第 1~4 发 Yaw 位置 mm */
    float   yaw_all_mm;             /* Yaw 整体偏置 mm */
    int32_t ten_pos[DART_SHOT_MAX];  /* 第 1~4 发变力位置 count */
    int32_t ten_all_pos;             /* 变力整体偏置 count */
} dart_preset_t;

/**
 * @brief  保存的载荷(V4/V5)
 */
typedef struct {
    loadcell_param_t lc;         /* 测力标定与反馈来源 */
    force_cfg_t      force;      /* 力闭环配置 */
    uint32_t         shot_total; /* 累计释放次数 */
    dart_preset_t    preset;     /* 每发预设表 */
} dart_param_payload_t;

/* 载荷超过槽容量时编译报错(数组长度为负) */
typedef char dart_param_size_check[(sizeof(dart_param_payload_t) <= PARAM_PAYLOAD_MAX) ? 1 : -1];

/* Exported variables --------------------------------------------------------*/
volatile dart_param_cmd_t  g_dart_param;   /* 调试器控制块 */
volatile dart_shot_total_t g_shot_total;   /* 累计测试次数 */

/* Private variables ---------------------------------------------------------*/
static uint8_t s_slot_buf[PARAM_SLOT_SIZE] __attribute__((aligned(32)));  /* 组装缓冲 */
static dart_param_payload_t s_stored;      /* Flash 中最新载荷 */
static uint32_t s_seen_total;              /* 上次看到的计数 */
static uint32_t s_change_ms;               /* 计数最近变化 ms */
static bool     s_auto_failed;             /* 上次自动保存失败 */
static uint32_t s_fail_ms;                 /* 上次失败时刻 ms */

/* Private functions ---------------------------------------------------------*/
static const uint8_t *Dart_Param_Base(void)
{
    return (const uint8_t *)DRV_FLASH_PARAM_ADDR;
}

/**
 * @brief  读取 RAM 中当前的预设表
 */
static void Dart_Param_Get_Preset(dart_preset_t *pr)
{
    Yaw_Get_Shot_Table(pr->yaw_mm, &pr->yaw_all_mm);
    Tension_Get_Shot_Table(pr->ten_pos, &pr->ten_all_pos);
}

/**
 * @brief  Yaw 位置是否为有限且量级合理的数(防 NaN/溢出)
 */
static bool Dart_Param_Mm_Ok(float v)
{
    return (v == v) && (v <= DART_PARAM_YAW_ABS_MAX_MM) && (v >= -DART_PARAM_YAW_ABS_MAX_MM);
}

/**
 * @brief  载入预设表；任一项不合格则整组保持配置表默认值
 * @retval true 已载入
 */
static bool Dart_Param_Apply_Preset(const dart_preset_t *pr)
{
    uint8_t i;
    bool ok = Dart_Param_Mm_Ok(pr->yaw_all_mm);

    for (i = 0U; i < DART_SHOT_MAX; i++) {
        ok = ok && Dart_Param_Mm_Ok(pr->yaw_mm[i]);
    }
    /* 两张表都通过软限位检查才一起写 */
    ok = ok && Yaw_Check_Shot_Table(pr->yaw_mm, pr->yaw_all_mm) &&
         Tension_Check_Shot_Table(pr->ten_pos, pr->ten_all_pos);
    if (ok) {
        (void)Yaw_Set_Shot_Table(pr->yaw_mm, pr->yaw_all_mm);
        (void)Tension_Set_Shot_Table(pr->ten_pos, pr->ten_all_pos);
    }
    return ok;
}

/**
 * @brief  执行一次保存
 * @param  full true：测力/力闭环取 RAM 当前值(手动保存)；
 *              false：沿用 Flash 中已有内容，只更新计数(自动保存)
 * @retval dart_param_res_e
 */
static uint8_t Dart_Param_Save(bool full)
{
    dart_param_payload_t payload;
    param_scan_t scan;
    uint32_t addr;
    const uint8_t *flash_slot;

    memcpy(&payload, &s_stored, sizeof(payload));
    if (full) {
        Loadcell_Get_Param(&payload.lc);
        Tension_Get_Force_Cfg(&payload.force);
        Dart_Param_Get_Preset(&payload.preset);
    }
    payload.shot_total = g_shot_total.total;

    Param_Scan(Dart_Param_Base(), DART_PARAM_SLOT_NUM, (uint16_t)DART_PARAM_VERSION,
               (uint16_t)sizeof(payload), &scan);
    if (scan.next_free < 0) {
        if (Drv_Flash_Erase_Param() != HAL_OK) {
            return (uint8_t)DART_PARAM_RES_ERASE_FAIL;
        }
        g_dart_param.erase_cnt++;
        scan.next_free = 0;
    }
    Param_Slot_Seal(s_slot_buf, (uint16_t)DART_PARAM_VERSION, scan.last_seq + 1U,
                    &payload, (uint16_t)sizeof(payload));
    addr = DRV_FLASH_PARAM_ADDR + ((uint32_t)scan.next_free * PARAM_SLOT_SIZE);
    if (Drv_Flash_Program(addr, s_slot_buf, PARAM_SLOT_SIZE) != HAL_OK) {
        return (uint8_t)DART_PARAM_RES_PROG_FAIL;
    }
    flash_slot = (const uint8_t *)addr;
    if ((memcmp(flash_slot, s_slot_buf, PARAM_SLOT_SIZE) != 0) ||
        !Param_Slot_Check(flash_slot, (uint16_t)DART_PARAM_VERSION, (uint16_t)sizeof(payload))) {
        return (uint8_t)DART_PARAM_RES_VERIFY_FAIL;
    }
    memcpy(&s_stored, &payload, sizeof(s_stored));
    g_shot_total.saved = payload.shot_total;
    g_dart_param.seq = scan.last_seq + 1U;
    g_dart_param.slot = scan.next_free;
    g_dart_param.bad_slots = scan.bad_slots;
    return (uint8_t)DART_PARAM_RES_OK;
}

#if DART_PARAM_STORE_ENABLE
/**
 * @brief  载入 V4 记录(V5 记录不存在时)：Yaw 旧值是角度，丢弃用默认 mm，其余照用
 * @retval true 已载入
 */
static bool Dart_Param_Load_V4(void)
{
    param_scan_t scan;
    dart_preset_t def;

    Param_Scan(Dart_Param_Base(), DART_PARAM_SLOT_NUM, (uint16_t)DART_PARAM_VERSION_V4,
               (uint16_t)sizeof(s_stored), &scan);
    if (scan.last_valid < 0) {
        return false;
    }
    Dart_Param_Get_Preset(&def);
    memcpy(&s_stored, Dart_Param_Base() + ((uint32_t)scan.last_valid * PARAM_SLOT_SIZE) + PARAM_HEAD_SIZE,
           sizeof(s_stored));
    memcpy(s_stored.preset.yaw_mm, def.yaw_mm, sizeof(s_stored.preset.yaw_mm));
    s_stored.preset.yaw_all_mm = def.yaw_all_mm;
    Loadcell_Apply_Param(&s_stored.lc);
    Tension_Apply_Force_Cfg(&s_stored.force);
    g_dart_param.preset_load = Dart_Param_Apply_Preset(&s_stored.preset) ? 1U : 2U;
    g_shot_total.total = s_stored.shot_total;
    g_shot_total.saved = s_stored.shot_total;
    return true;
}

/**
 * @brief  载入 V3 记录的测力/力闭环/计数部分(V5、V4 记录都不存在时)
 * @retval true 已载入；预设表保持默认
 */
static bool Dart_Param_Load_V3(void)
{
    param_scan_t scan;
    dart_param_payload_v3_t old;

    Param_Scan(Dart_Param_Base(), DART_PARAM_SLOT_NUM, (uint16_t)DART_PARAM_VERSION_V3,
               (uint16_t)sizeof(old), &scan);
    if (scan.last_valid < 0) {
        return false;
    }
    memcpy(&old, Dart_Param_Base() + ((uint32_t)scan.last_valid * PARAM_SLOT_SIZE) + PARAM_HEAD_SIZE,
           sizeof(old));
    memcpy(&s_stored.lc, &old.lc, sizeof(s_stored.lc));
    memcpy(&s_stored.force, &old.force, sizeof(s_stored.force));
    s_stored.shot_total = old.shot_total;
    Loadcell_Apply_Param(&s_stored.lc);
    Tension_Apply_Force_Cfg(&s_stored.force);
    g_shot_total.total = old.shot_total;
    g_shot_total.saved = old.shot_total;
    return true;
}

/**
 * @brief  载入 V2 记录的测力/力闭环部分(V5~V3 记录都不存在时)
 * @retval true 已载入
 */
static bool Dart_Param_Load_V2(void)
{
    param_scan_t scan;
    dart_param_payload_v2_t old;

    Param_Scan(Dart_Param_Base(), DART_PARAM_SLOT_NUM, (uint16_t)DART_PARAM_VERSION_V2,
               (uint16_t)sizeof(old), &scan);
    if (scan.last_valid < 0) {
        return false;
    }
    memcpy(&old, Dart_Param_Base() + ((uint32_t)scan.last_valid * PARAM_SLOT_SIZE) + PARAM_HEAD_SIZE,
           sizeof(old));
    memcpy(&s_stored.lc, &old.lc, sizeof(s_stored.lc));
    memcpy(&s_stored.force, &old.force, sizeof(s_stored.force));
    Loadcell_Apply_Param(&s_stored.lc);
    Tension_Apply_Force_Cfg(&s_stored.force);
    return true;
}
#endif

/**
 * @brief  载入/保存结果 -> 日志文字
 */
static const char *Param_Res_Text(uint8_t res)
{
    switch (res) {
    case DART_PARAM_RES_OK:          return "\xE6\x88\x90\xE5\x8A\x9F";  /* 成功 */
    case DART_PARAM_RES_DENIED:      return "\xE8\xA2\xAB\xE6\x8B\x92(\xE4\xB8\x8D\xE5\x9C\xA8\xE5\xAE\x89\xE5\x85\xA8\xE6\xA1\xA3\xE6\x88\x96\xE7\x94\xB5\xE6\x9C\xBA\xE6\x9C\x89\xE8\xBE\x93\xE5\x87\xBA)";  /* 被拒(不在安全档或电机有输出) */
    case DART_PARAM_RES_ERASE_FAIL:  return "\xE5\xA4\xB1\xE8\xB4\xA5(\xE6\x93\xA6\xE9\x99\xA4)";  /* 失败(擦除) */
    case DART_PARAM_RES_PROG_FAIL:   return "\xE5\xA4\xB1\xE8\xB4\xA5(\xE5\x86\x99\xE5\x85\xA5)";  /* 失败(写入) */
    case DART_PARAM_RES_VERIFY_FAIL: return "\xE5\xA4\xB1\xE8\xB4\xA5(\xE6\xA0\xA1\xE9\xAA\x8C)";  /* 失败(校验) */
    case DART_PARAM_RES_DISABLED:    return "\xE6\x9C\xAA\xE5\x90\xAF\xE7\x94\xA8";  /* 未启用 */
    case DART_PARAM_RES_EMPTY:       return "Flash\xE4\xB8\xBA\xE7\xA9\xBA\xEF\xBC\x8C\xE7\x94\xA8\xE9\xBB\x98\xE8\xAE\xA4\xE5\x80\xBC";  /* Flash为空，用默认值 */
    case DART_PARAM_RES_NO_VALID:    return "\xE6\x97\xA0\xE6\x9C\x89\xE6\x95\x88\xE8\xAE\xB0\xE5\xBD\x95\xEF\xBC\x8C\xE7\x94\xA8\xE9\xBB\x98\xE8\xAE\xA4\xE5\x80\xBC";  /* 无有效记录，用默认值 */
    case DART_PARAM_RES_OLD_OK:      return "\xE6\x97\xA7\xE7\x89\x88\xE8\xAE\xB0\xE5\xBD\x95\xEF\xBC\x8C\xE7\xBC\xBA\xE9\xA1\xB9\xE7\x94\xA8\xE9\xBB\x98\xE8\xAE\xA4\xE5\x80\xBC";  /* 旧版记录，缺项用默认值 */
    case DART_PARAM_RES_WDG_ON:      return "\xE8\xA2\xAB\xE6\x8B\x92(\xE7\x9C\x8B\xE9\x97\xA8\xE7\x8B\x97\xE8\xB6\x85\xE6\x97\xB6\xE5\xA4\xAA\xE7\x9F\xAD)";  /* 被拒(看门狗超时太短) */
    default:                         return "\xE6\x9C\xAA\xE6\x89\xA7\xE8\xA1\x8C";  /* 未执行 */
    }
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  上电载入(在 Loadcell_Init、Tension_Init 之后，调度器启动前)
 */
void Dart_Param_Init(void)
{
#if DART_PARAM_STORE_ENABLE
    param_scan_t scan;
#endif

    /* 无记录时 Flash 内容等同上电默认值；padding 清零保证 CRC 可复现 */
    memset(&s_stored, 0, sizeof(s_stored));
    Loadcell_Get_Param(&s_stored.lc);
    Tension_Get_Force_Cfg(&s_stored.force);
    Dart_Param_Get_Preset(&s_stored.preset);
    g_shot_total.total = 0U;
    g_shot_total.saved = 0U;
    g_dart_param.slot = -1;
    g_dart_param.preset_load = 0U;
#if DART_PARAM_STORE_ENABLE
    Param_Scan(Dart_Param_Base(), DART_PARAM_SLOT_NUM, (uint16_t)DART_PARAM_VERSION,
               (uint16_t)sizeof(s_stored), &scan);
    g_dart_param.bad_slots = scan.bad_slots;
    if (scan.last_valid >= 0) {
        memcpy(&s_stored, Dart_Param_Base() + ((uint32_t)scan.last_valid * PARAM_SLOT_SIZE) + PARAM_HEAD_SIZE,
               sizeof(s_stored));
        Loadcell_Apply_Param(&s_stored.lc);
        Tension_Apply_Force_Cfg(&s_stored.force);
        /* 越界时保留 s_stored 原样(与 Flash 一致)，RAM 用默认表 */
        g_dart_param.preset_load = Dart_Param_Apply_Preset(&s_stored.preset) ? 1U : 2U;
        g_shot_total.total = s_stored.shot_total;
        g_shot_total.saved = s_stored.shot_total;
        g_dart_param.seq = scan.last_seq;
        g_dart_param.slot = scan.last_valid;
        g_dart_param.load_result = (uint8_t)DART_PARAM_RES_OK;
    } else if (Dart_Param_Load_V4() || Dart_Param_Load_V3() || Dart_Param_Load_V2()) {
        g_dart_param.load_result = (uint8_t)DART_PARAM_RES_OLD_OK;
    } else {
        g_dart_param.load_result = (scan.next_free == 0) ? (uint8_t)DART_PARAM_RES_EMPTY :
                                                           (uint8_t)DART_PARAM_RES_NO_VALID;
    }
#else
    g_dart_param.load_result = (uint8_t)DART_PARAM_RES_DISABLED;
#endif
    s_seen_total = g_shot_total.total;
    s_change_ms = HAL_GetTick();
}

/**
 * @brief  请求一次手动保存(串口屏)，下一周期 Dart_Param_Poll 执行
 * @note   结果见 g_dart_param.last_result，done_cnt 递增表示已处理
 */
void Dart_Param_Request_Save(void)
{
    g_dart_param.save_req = 1U;
}

/**
 * @brief  累计测试次数 +1，在释放时调用(控制任务)
 */
void Dart_Param_Shot_Inc(void)
{
    g_shot_total.total++;
}

/**
 * @brief  处理手动保存请求与计数自动保存，CommunityTask 调用
 * @param  save_allowed SAFE 且电机无输出、未回退
 */
void Dart_Param_Poll(bool save_allowed)
{
    static bool s_load_logged = false;   /* 载入结果已写日志 */
    uint32_t now = HAL_GetTick();
    uint32_t total = g_shot_total.total;
    uint8_t res;

    if (!s_load_logged) {
        s_load_logged = true;
        (void)Log_Printf((g_dart_param.preset_load == 2U) ? LOG_LVL_WARN : LOG_LVL_INFO,
                         "\xE8\xBD\xBD\xE5\x85\xA5\xE5\x8F\x82\xE6\x95\xB0\xEF\xBC\x9A%s\xEF\xBC\x8C\xE9\xA2\x84\xE8\xAE\xBE\xE8\xA1\xA8%s", Param_Res_Text(g_dart_param.load_result),  /* 载入参数：%s，预设表%s */
                         (g_dart_param.preset_load == 1U) ? "\xE5\xB7\xB2\xE8\xBD\xBD\xE5\x85\xA5" :  /* 已载入 */
                         (g_dart_param.preset_load == 2U) ? "\xE8\xB6\x8A\xE7\x95\x8C\xEF\xBC\x8C\xE6\x94\xB9\xE7\x94\xA8\xE9\xBB\x98\xE8\xAE\xA4" : "\xE7\x94\xA8\xE9\xBB\x98\xE8\xAE\xA4");  /* 越界，改用默认 | 用默认 */
    }

    /* 计数变化(释放或调试器写初值)后重新计静置时间 */
    if (total != s_seen_total) {
        s_seen_total = total;
        s_change_ms = now;
    }

    if (g_dart_param.save_req != 0U) {
        g_dart_param.save_req = 0U;
#if DART_PARAM_STORE_ENABLE
#if !DART_FLASH_WRITE_SAFE
        /* 擦扇区停顿长于看门狗超时，写了会复位 */
        res = (uint8_t)DART_PARAM_RES_WDG_ON;
        (void)save_allowed;
#else
        if (!save_allowed) {
            res = (uint8_t)DART_PARAM_RES_DENIED;
        } else {
            g_dart_param.busy = 1U;
            Dart_Wdg_Long_Begin();
            res = Dart_Param_Save(true);
            Dart_Wdg_Long_End();
            g_dart_param.busy = 0U;
            if (res == (uint8_t)DART_PARAM_RES_OK) {
                g_dart_param.save_cnt++;
            }
        }
#endif
#else
        res = (uint8_t)DART_PARAM_RES_DISABLED;
#endif
        g_dart_param.last_result = res;
        g_dart_param.done_cnt++;
        (void)Log_Printf((res == (uint8_t)DART_PARAM_RES_OK) ? LOG_LVL_INFO : LOG_LVL_WARN,
                         "\xE4\xBF\x9D\xE5\xAD\x98\xE5\x8F\x82\xE6\x95\xB0\xEF\xBC\x9A%s\xEF\xBC\x8C\xE5\xBA\x8F\xE5\x8F\xB7%lu\xEF\xBC\x8C\xE6\xA7\xBD\xE4\xBD\x8D%ld", Param_Res_Text(res),  /* 保存参数：%s，序号%lu，槽位%ld */
                         (unsigned long)g_dart_param.seq, (long)g_dart_param.slot);
        return;
    }

#if DART_PARAM_STORE_ENABLE && SHOT_TOTAL_AUTOSAVE_ENABLE && DART_FLASH_WRITE_SAFE
    /* 比赛配置或看门狗超时短时不自动写 Flash */
    if (!Param_Auto_Save_Due(save_allowed, total, g_shot_total.saved, now, s_change_ms,
                             SHOT_TOTAL_SAVE_DELAY_MS, s_auto_failed, s_fail_ms,
                             SHOT_TOTAL_RETRY_MS)) {
        return;
    }
    g_dart_param.busy = 1U;
    Dart_Wdg_Long_Begin();
    res = Dart_Param_Save(false);
    Dart_Wdg_Long_End();
    g_dart_param.busy = 0U;
    g_shot_total.last_result = res;
    s_auto_failed = (res != (uint8_t)DART_PARAM_RES_OK);
    s_fail_ms = HAL_GetTick();
    if (!s_auto_failed) {
        g_shot_total.auto_save_cnt++;
    }
    (void)Log_Printf(s_auto_failed ? LOG_LVL_WARN : LOG_LVL_INFO,
                     "\xE7\xB4\xAF\xE8\xAE\xA1\xE5\x8F\x91\xE5\xB0\x84%lu\xE6\xAC\xA1\xEF\xBC\x8C\xE4\xBF\x9D\xE5\xAD\x98%s", (unsigned long)total, Param_Res_Text(res));  /* 累计发射%lu次，保存%s */
#else
    (void)save_allowed;
#endif
}
