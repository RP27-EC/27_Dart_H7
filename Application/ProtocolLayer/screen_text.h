/**
 ******************************************************************************
 * @file    screen_text.h
 * @author  RobotPilots 镖架电控
 * @brief   串口屏中文文字表与选字逻辑(纯头文件，无 HAL 依赖)
 * @version V1.0
 * @date    2026-12-12
 ******************************************************************************
 * @attention
 *  1. 只由 screen_protocol.c 与 host_check/check_screen_text.c 包含。
 *  2. 字符串为 GB2312 字节转义，注释为原文；下标与对应枚举一致，
 *     枚举增删时必须同步改表。
 *  3. 屏字库 24px，一行最多约 18 个汉字。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __SCREEN_TEXT_H
#define __SCREEN_TEXT_H

/* Includes ------------------------------------------------------------------*/
#include <stddef.h>
#include <stdio.h>
#include "fault.h"
#include "fire_gate.h"
#include "dart_fsm.h"
#include "tf_log.h"
#include "force_ctrl.h"
#include "mech_axis.h"
#include "dart_app.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  提醒项：不算故障，但影响发射，排在故障后面
 */
typedef enum {
    SCREEN_NOTE_JUDGE = 0,   /* 裁判离线 */
    SCREEN_NOTE_ZERO,        /* 有轴未找零 */
    SCREEN_NOTE_LOADCELL,    /* 测力无数据 */
    SCREEN_NOTE_ENERGY,      /* 储能未确认 */
    SCREEN_NOTE_LC_DIFF,     /* 两路拉力差大，只提醒 */
    SCREEN_NOTE_NUM,         /* 提醒总数 */
} screen_note_e;

#define SCREEN_FIRE_DENY_NUM    (12U)   /* 发射拒绝原因数 */
#define SCREEN_START_DENY_NUM   (10U)   /* 启动拒绝原因数 */
#define SCREEN_UNLOAD_DENY_NUM  (8U)    /* 卸力/打开拒绝原因数 */
#define SCREEN_FORCE_ERR_NUM    (9U)    /* 力环失败原因数 */
#define SCREEN_AXIS_ERR_NUM     (5U)    /* 轴故障原因数 */

/* Private variables ---------------------------------------------------------*/
/* 故障名称，下标 fault_code_e */
static const char *const s_fault_name[FAULT_NUM] = {
    "\xD2\xA3\xBF\xD8\xC0\xEB\xCF\xDF",   /* 遥控离线 */
    "\xC9\xCF\xCC\xC5\xD7\xF3\xB5\xE7\xBB\xFA\xC0\xEB\xCF\xDF",   /* 上膛左电机离线 */
    "\xC9\xCF\xCC\xC5\xD3\xD2\xB5\xE7\xBB\xFA\xC0\xEB\xCF\xDF",   /* 上膛右电机离线 */
    "\xB1\xE4\xC1\xA6\xB5\xE7\xBB\xFA\xC0\xEB\xCF\xDF",   /* 变力电机离线 */
    "Yaw\xB5\xE7\xBB\xFA\xC0\xEB\xCF\xDF",   /* Yaw电机离线 */
    "\xC9\xCF\xCC\xC5\xD6\xE1\xB9\xCA\xD5\xCF",   /* 上膛轴故障 */
    "\xB1\xE4\xC1\xA6\xD6\xE1\xB9\xCA\xD5\xCF",   /* 变力轴故障 */
    "Yaw\xD6\xE1\xB9\xCA\xD5\xCF",   /* Yaw轴故障 */
    "\xB5\xA5\xB7\xA2\xB2\xBD\xD6\xE8\xB3\xAC\xCA\xB1",   /* 单发步骤超时 */
    "\xB6\xAF\xD7\xF7\xC7\xEB\xC7\xF3\xB1\xBB\xBE\xDC",   /* 动作请求被拒 */
    "\xC1\xA6\xB1\xD5\xBB\xB7\xCA\xA7\xB0\xDC",   /* 力闭环失败 */
    "\xCA\xD3\xBE\xF5\xBE\xAB\xC3\xE9\xCA\xA7\xB0\xDC",   /* 视觉精瞄失败 */
    "CAN\xC6\xF4\xB6\xAF\xCA\xA7\xB0\xDC",   /* CAN启动失败 */
};

/* 故障怎么查 */
static const char *const s_fault_hint[FAULT_NUM] = {
    "\xB2\xE9\xD2\xA3\xBF\xD8\xC6\xF7\xBF\xAA\xBB\xFA\xBA\xCD\xBD\xD3\xCA\xD5\xBB\xFA\xCF\xDF",   /* 查遥控器开机和接收机线 */
    "\xB2\xE9""CAN1\xBA\xCD\xB9\xA9\xB5\xE7,\xB5\xE7\xB5\xF7ID 3",   /* 查CAN1和供电,电调ID 3 */
    "\xB2\xE9""CAN1\xBA\xCD\xB9\xA9\xB5\xE7,\xB5\xE7\xB5\xF7ID 2",   /* 查CAN1和供电,电调ID 2 */
    "\xB2\xE9""CAN1\xBA\xCD\xB9\xA9\xB5\xE7,\xB5\xE7\xB5\xF7ID 1",   /* 查CAN1和供电,电调ID 1 */
    "\xB2\xE9""CAN2\xBA\xCD\xB9\xA9\xB5\xE7,\xB5\xE7\xB5\xF7ID 4",   /* 查CAN2和供电,电调ID 4 */
    "\xB2\xE9\xBF\xA8\xD6\xCD\xBA\xF3S1\xB2\xA6\xB5\xBD\xCF\xC2\xC7\xE5\xB3\xFD",   /* 查卡滞后S1拨到下清除 */
    "\xB2\xE9\xBF\xA8\xD6\xCD\xBA\xF3S1\xB2\xA6\xB5\xBD\xCF\xC2\xC7\xE5\xB3\xFD",   /* 查卡滞后S1拨到下清除 */
    "\xB2\xE9\xBF\xA8\xD6\xCD\xBA\xF3S1\xB2\xA6\xB5\xBD\xCF\xC2\xC7\xE5\xB3\xFD",   /* 查卡滞后S1拨到下清除 */
    "\xBF\xB4\xBC\xC7\xC2\xBC\xD2\xB3\xC4\xC4\xB2\xBD\xBF\xA8\xD7\xA1,S1\xB2\xA6\xCF\xC2\xC7\xE5\xB3\xFD",   /* 看记录页哪步卡住,S1拨下清除 */
    "\xB2\xE9\xD5\xD2\xC1\xE3\xBA\xCD\xCF\xDE\xCE\xBB,S1\xB2\xA6\xCF\xC2\xC7\xE5\xB3\xFD",   /* 查找零和限位,S1拨下清除 */
    "\xB2\xE9\xB2\xE2\xC1\xA6\xCF\xDF,\xBF\xB4\xBC\xC7\xC2\xBC\xD2\xB3\xD4\xAD\xD2\xF2",   /* 查测力线,看记录页原因 */
    "\xB2\xE9\xD0\xA1\xB5\xE7\xC4\xD4\xBA\xCDUSB\xCF\xDF",   /* 查小电脑和USB线 */
    "\xD6\xD8\xD0\xC2\xC9\xCF\xB5\xE7,\xC8\xD4\xB1\xA8\xD4\xF2\xB2\xE9\xB9\xCC\xBC\xFE",   /* 重新上电,仍报则查固件 */
};

/* 提醒名称，下标 screen_note_e */
static const char *const s_note_name[SCREEN_NOTE_NUM] = {
    "\xB2\xC3\xC5\xD0\xC0\xEB\xCF\xDF",   /* 裁判离线 */
    "\xBB\xFA\xB9\xB9\xCE\xB4\xD5\xD2\xC1\xE3",   /* 机构未找零 */
    "\xB2\xE2\xC1\xA6\xCE\xDE\xCA\xFD\xBE\xDD",   /* 测力无数据 */
    "\xB4\xA2\xC4\xDC\xCE\xB4\xC8\xB7\xC8\xCF",   /* 储能未确认 */
    "\xC1\xBD\xC2\xB7\xC0\xAD\xC1\xA6\xB2\xEE\xB4\xF3",   /* 两路拉力差大 */
};

/* 提醒怎么办 */
static const char *const s_note_hint[SCREEN_NOTE_NUM] = {
    "\xB2\xE9\xB2\xC3\xC5\xD0\xCF\xB5\xCD\xB3\xB4\xAE\xBF\xDA\xCF\xDF",   /* 查裁判系统串口线 */
    "\xCA\xD6\xB6\xAF\xB5\xB5S2\xC9\xCF,\xB2\xA6\xC2\xD6\xCF\xC2\xB2\xA6\xD5\xD2\xC1\xE3",   /* 手动档S2上,拨轮下拨找零 */
    "\xB2\xE9\xB2\xE2\xC1\xA6\xB9\xA9\xB5\xE7\xBA\xCD\xBD\xD3\xCF\xDF",   /* 查测力供电和接线 */
    "S1,S2\xB2\xA6\xC9\xCF,\xC9\xCF\xB2\xA6\xB5\xBD\xCB\xF8\xB4\xF2\xBF\xAA",   /* S1,S2拨上,上拨到锁打开 */
    "\xB2\xBB\xD3\xB0\xCF\xEC\xB7\xA2\xC9\xE4,\xB2\xE9\xC9\xFE\xD7\xD3\xBA\xCD\xBB\xAC\xC2\xD6",   /* 不影响发射,查绳子和滑轮 */
};

/* 发射拒绝原因，下标 = 位号 */
static const char *const s_fire_deny[SCREEN_FIRE_DENY_NUM] = {
    "\xB2\xBB\xD4\xDA\xB0\xEB\xD7\xD4\xB6\xAF\xB5\xB5",   /* 不在半自动档 */
    "\xD2\xA3\xBF\xD8\xC0\xEB\xCF\xDF",   /* 遥控离线 */
    "\xD3\xD0\xB9\xCA\xD5\xCF",   /* 有故障 */
    "\xB5\xE7\xBB\xFA\xC0\xEB\xCF\xDF",   /* 电机离线 */
    "\xCE\xB4\xD5\xD2\xC1\xE3",   /* 未找零 */
    "\xC8\xF6\xB7\xC5\xC6\xF7\xCE\xB4\xCB\xF8\xD6\xB9",   /* 撒放器未锁止 */
    "\xC9\xCF\xCC\xC5\xC3\xBB\xBB\xD8\xCE\xBB",   /* 上膛没回位 */
    "Yaw\xC3\xBB\xB5\xBD\xCE\xBB",   /* Yaw没到位 */
    "\xB1\xE4\xC1\xA6\xC3\xBB\xB5\xBD\xCE\xBB",   /* 变力没到位 */
    "\xB9\xA9\xB5\xAF\xCE\xB4\xBD\xE1\xCA\xF8",   /* 供弹未结束 */
    "\xB2\xC3\xC5\xD0\xB2\xBB\xD4\xCA\xD0\xED",   /* 裁判不允许 */
    "\xC8\xB1\xCB\xAB\xBF\xD8\xBC\xFE\xC8\xB7\xC8\xCF",   /* 缺双控件确认 */
};

/* 启动拒绝原因，下标 = 位号 */
static const char *const s_start_deny[SCREEN_START_DENY_NUM] = {
    "\xCE\xB4\xD5\xD2\xC1\xE3",   /* 未找零 */
    "\xB4\xA2\xC4\xDC\xCE\xB4\xC8\xB7\xC8\xCF",   /* 储能未确认 */
    "\xD2\xD1\xB4\xA2\xC4\xDC",   /* 已储能 */
    "\xCB\xC4\xB7\xA2\xD2\xD1\xB4\xF2\xCD\xEA",   /* 四发已打完 */
    "\xD3\xD0\xB9\xCA\xD5\xCF",   /* 有故障 */
    "\xB5\xE7\xBB\xFA\xC0\xEB\xCF\xDF",   /* 电机离线 */
    "\xB9\xA9\xB5\xAF\xCE\xB4\xBD\xE1\xCA\xF8",   /* 供弹未结束 */
    "\xB9\xA9\xB5\xAF\xD6\xD0\xB6\xCF\xB9\xFD",   /* 供弹中断过 */
    "\xB9\xA9\xB5\xAF\xCE\xB4\xB1\xEA\xB6\xA8",   /* 供弹未标定 */
    "\xB2\xE2\xC1\xA6\xB6\xCF,\xC7\xEB\xBF\xB4\xBB\xAC\xCC\xA8",   /* 测力断,请看滑台 */
};

/* 卸力拒绝原因，下标 = 位号 */
static const char *const s_unload_deny[SCREEN_UNLOAD_DENY_NUM] = {
    "\xC9\xCF\xCC\xC5\xCE\xB4\xD5\xD2\xC1\xE3",   /* 上膛未找零 */
    "\xC9\xCF\xCC\xC5\xB5\xE7\xBB\xFA\xC0\xEB\xCF\xDF",   /* 上膛电机离线 */
    "\xC9\xCF\xCC\xC5\xBB\xF2\xB1\xE4\xC1\xA6\xB9\xCA\xD5\xCF",   /* 上膛或变力故障 */
    "\xB1\xE4\xC1\xA6\xCE\xB4\xD5\xD2\xC1\xE3",   /* 变力未找零 */
    "\xC0\xAD\xC1\xA6\xB5\xCD\xCE\xB4\xBF\xDB\xD7\xA1",   /* 拉力低未扣住 */
    "\xC0\xAD\xC1\xA6\xB8\xDF\xD2\xC9\xBF\xDB\xD7\xA1",   /* 拉力高疑扣住 */
    "\xB2\xE2\xC1\xA6\xCE\xDE\xD0\xA7",   /* 测力无效 */
    "\xC9\xCF\xCC\xC5\xB2\xBB\xD4\xDA\xB6\xA5\xB2\xBF",   /* 上膛不在顶部 */
};

/* 发射被拒怎么办，下标与 s_fire_deny 相同 */
static const char *const s_fire_hint[SCREEN_FIRE_DENY_NUM] = {
    "S1\xB2\xA6\xB5\xBD\xD6\xD0\xBC\xE4",   /* S1拨到中间 */
    "\xB2\xE9\xD2\xA3\xBF\xD8\xC6\xF7\xBF\xAA\xBB\xFA\xBA\xCD\xBD\xD3\xCA\xD5\xBB\xFA\xCF\xDF",   /* 查遥控器开机和接收机线 */
    "\xBD\xF8\xB9\xCA\xD5\xCF\xD2\xB3\xBF\xB4\xB4\xA6\xC0\xED\xB0\xEC\xB7\xA8",   /* 进故障页看处理办法 */
    "\xB2\xE9\xB5\xE7\xB5\xF7\xB9\xA9\xB5\xE7\xBA\xCD""CAN\xCF\xDF",   /* 查电调供电和CAN线 */
    "\xCF\xC2\xB2\xA6\xD6\xD0\xD6\xB9\xBA\xF3\xD6\xD8\xD0\xC2\xD5\xD2\xC1\xE3",   /* 下拨中止后重新找零 */
    "\xCF\xC2\xB2\xA6\xD6\xD0\xD6\xB9\xBA\xF3\xD6\xD8\xD0\xC2\xC9\xCF\xCC\xC5",   /* 下拨中止后重新上膛 */
    "\xB5\xC8\xC9\xCF\xCC\xC5\xBB\xD8\xB5\xBD\xB6\xA5\xB2\xBF\xD4\xD9\xB2\xA6",   /* 等上膛回到顶部再拨 */
    "\xB5\xC8Yaw\xCD\xA3\xCE\xC8\xD4\xD9\xB2\xA6",   /* 等Yaw停稳再拨 */
    "\xB5\xC8\xB1\xE4\xC1\xA6\xCD\xA3\xCE\xC8\xD4\xD9\xB2\xA6",   /* 等变力停稳再拨 */
    "\xB5\xC8\xB9\xA9\xB5\xAF\xCD\xA3\xCF\xC2\xD4\xD9\xB2\xA6",   /* 等供弹停下再拨 */
    "\xB5\xC8\xB2\xC3\xC5\xD0\xB7\xC5\xD0\xD0\xD4\xD9\xB2\xA6",   /* 等裁判放行再拨 */
    "\xD3\xD2\xD2\xA1\xB8\xCB\xCD\xC6\xC2\xFA\xD4\xD9\xC9\xCF\xB2\xA6",   /* 右摇杆推满再上拨 */
};

/* 启动被拒怎么办，下标与 s_start_deny 相同 */
static const char *const s_start_hint[SCREEN_START_DENY_NUM] = {
    "S1,S2\xB2\xA6\xC9\xCF,\xCF\xC2\xB2\xA6\xD5\xD2\xC1\xE3",   /* S1,S2拨上,下拨找零 */
    "S1,S2\xB2\xA6\xC9\xCF,\xC9\xCF\xB2\xA6\xB5\xBD\xCB\xF8\xB4\xF2\xBF\xAA",   /* S1,S2拨上,上拨到锁打开 */
    "S1,S2\xB2\xA6\xC9\xCF,\xC1\xAC\xB2\xA6\xC1\xBD\xCF\xC2\xD0\xB6\xC1\xA6",   /* S1,S2拨上,连拨两下卸力 */
    "S1\xC9\xCFS2\xD6\xD0,\xCF\xC2\xB2\xA6\xBB\xBB\xB7\xA2\xBA\xC5",   /* S1上S2中,下拨换发号 */
    "\xBD\xF8\xB9\xCA\xD5\xCF\xD2\xB3\xBF\xB4\xB4\xA6\xC0\xED\xB0\xEC\xB7\xA8",   /* 进故障页看处理办法 */
    "\xB2\xE9\xB5\xE7\xB5\xF7\xB9\xA9\xB5\xE7\xBA\xCD""CAN\xCF\xDF",   /* 查电调供电和CAN线 */
    "\xB5\xC8\xB9\xA9\xB5\xAF\xCD\xA3\xCF\xC2\xD4\xD9\xB2\xA6",   /* 等供弹停下再拨 */
    "\xC8\xCB\xB9\xA4\xB9\xD2\xBA\xC3\xEF\xDA,S2\xCF\xC2\xC9\xCF\xB2\xA6",   /* 人工挂好镖,S2下上拨 */
    "\xBB\xBB\xB5\xBD\xB5\xDA""1\xB7\xA2,\xC8\xCB\xB9\xA4\xD7\xB0\xEF\xDA",   /* 换到第1发,人工装镖 */
    "\xC3\xBB\xBF\xDB\xD7\xC5\xD4\xD9\xB2\xA6""1\xCF\xC2,\xBF\xDB\xD7\xC5\xD0\xB6\xC1\xA6",   /* 没扣着再拨1下,扣着卸力 */
};

/* 卸力被拒怎么办，下标与 s_unload_deny 相同 */
static const char *const s_unload_hint[SCREEN_UNLOAD_DENY_NUM] = {
    "S1,S2\xB2\xA6\xC9\xCF,\xCF\xC2\xB2\xA6\xD5\xD2\xC1\xE3",   /* S1,S2拨上,下拨找零 */
    "\xB2\xE9\xC9\xCF\xCC\xC5\xB5\xE7\xB5\xF7\xB9\xA9\xB5\xE7\xBA\xCD""CAN\xCF\xDF",   /* 查上膛电调供电和CAN线 */
    "\xB2\xE9\xBF\xA8\xD6\xCD,S1\xB2\xA6\xCF\xC2\xC7\xE5\xB3\xFD",   /* 查卡滞,S1拨下清除 */
    "S1,S2\xB2\xA6\xC9\xCF,\xCF\xC2\xB2\xA6\xD5\xD2\xC1\xE3",   /* S1,S2拨上,下拨找零 */
    "\xC3\xBB\xBF\xDB\xD7\xA1,\xB2\xBB\xD3\xC3\xD0\xB6\xC1\xA6",   /* 没扣住,不用卸力 */
    "S1,S2\xB2\xA6\xC9\xCF,\xC1\xAC\xB2\xA6\xC1\xBD\xCF\xC2\xD0\xB6\xC1\xA6",   /* S1,S2拨上,连拨两下卸力 */
    "\xB2\xE9\xB2\xE2\xC1\xA6\xB9\xA9\xB5\xE7\xBA\xCD\xBD\xD3\xCF\xDF",   /* 查测力供电和接线 */
    "\xCF\xC8\xC8\xC3\xC9\xCF\xCC\xC5\xBB\xD8\xB5\xBD\xB6\xA5\xB2\xBF",   /* 先让上膛回到顶部 */
};

/* 流程中止后怎么办：查明后上拨继续,或去卸力 */
static const char *const s_abort_hint = "\xB2\xE9\xC3\xF7\xBA\xF3\xC9\xCF\xB2\xA6\xBC\xCC\xD0\xF8,\xBB\xF2\xC8\xA5\xD0\xB6\xC1\xA6";

/* 力环失败原因，下标 force_err_e */
static const char *const s_force_err[SCREEN_FORCE_ERR_NUM] = {
    "\xD4\xAD\xD2\xF2\xCE\xB4\xD6\xAA",   /* 原因未知 */
    "\xB2\xCE\xCA\xFD\xCE\xB4\xC5\xE4\xD6\xC3",   /* 参数未配置 */
    "\xB2\xE2\xC1\xA6\xCE\xDE\xD0\xA7",   /* 测力无效 */
    "\xB5\xF7\xBD\xDA\xB3\xAC\xCA\xB1",   /* 调节超时 */
    "\xD0\xDE\xD5\xFD\xB3\xAC\xCF\xDE",   /* 修正超限 */
    "\xBB\xD8\xCD\xCB\xB9\xFD\xB6\xE0",   /* 回退过多 */
    "\xD6\xD8\xB5\xF7\xB9\xFD\xB6\xE0",   /* 重调过多 */
    "\xD6\xE1\xB1\xBB\xBE\xDC",   /* 轴被拒 */
    "\xD2\xD1\xC8\xA1\xCF\xFB",   /* 已取消 */
};

/* 轴故障原因，下标 mech_axis_err_e */
static const char *const s_axis_err[SCREEN_AXIS_ERR_NUM] = {
    "",   /* 无 */
    "\xD5\xD2\xC1\xE3\xB3\xAC\xCA\xB1",   /* 找零超时 */
    "\xD4\xCB\xB6\xAF\xB3\xAC\xCA\xB1",   /* 运动超时 */
    "\xB6\xC2\xD7\xAA",   /* 堵转 */
    "\xC0\xEB\xCF\xDF",   /* 离线 */
};

/* 单发步骤名(GB2312)，下标 shot_step_e */
static const char *const s_step_name[SHOT_STEP_NUM] = {
    "\xBF\xD5\xCF\xD0",                  /* 空闲 */
    "\xC9\xCF\xCC\xC5\xD7\xBC\xB1\xB8",  /* 上膛准备 */
    "\xBC\xF4\xB2\xE6\xCB\xCD\xEF\xDA",  /* 剪叉送镖 */
    "\xD4\xBD\xB9\xFD\xEF\xDA",          /* 越过镖 */
    "\xBB\xD8\xB9\xB4\xB9\xD2\xEF\xDA",  /* 回勾挂镖 */
    "\xBC\xF4\xB2\xE6\xC9\xFD\xC6\xF0",  /* 剪叉升起 */
    "\xBF\xEC\xCB\xD9\xC9\xCF\xCC\xC5",  /* 快速上膛 */
    "\xC2\xFD\xCB\xD9\xCF\xC2\xC0\xAD",  /* 慢速下拉 */
    "\xCB\xF8\xD6\xB9",                  /* 锁止 */
    "\xC9\xCF\xCC\xC5\xBB\xD8\xCE\xBB",  /* 上膛回位 */
    "\xC3\xE9\xD7\xBC\xB5\xF7\xC1\xA6",  /* 瞄准调力 */
    "\xB4\xFD\xB7\xA2",                  /* 待发 */
    "\xD2\xD1\xCA\xCD\xB7\xC5",          /* 已释放 */
    "\xB8\xB4\xCE\xBB",                  /* 复位 */
    "\xD2\xD1\xD6\xD0\xD6\xB9",          /* 已中止 */
};

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  掩码中为 1 的位数
 */
static uint8_t Screen_Count_Bits(uint32_t mask)
{
    uint8_t n = 0U;

    for (; mask != 0U; mask &= mask - 1U) {
        n++;
    }
    return n;
}

/**
 * @brief  拒绝原因 -> 文字：取位号最小的一条，多于一条时注明总数
 * @param  mask 原因位
 * @param  drop 有其它原因时不计的位(由其它原因引起)
 */
static void Screen_Deny_Text(char *out, size_t len, uint32_t mask, uint32_t drop,
                             const char *const *tab, uint8_t num)
{
    uint8_t i;
    uint8_t n;

    if ((mask & ~drop) != 0U) {
        mask &= ~drop;
    }
    n = Screen_Count_Bits(mask);
    for (i = 0U; i < num; i++) {
        if ((mask & (1UL << i)) != 0U) {
            if (n > 1U) {
                (void)snprintf(out, len, "%s \xB5\xC8%u\xCF\xEE", tab[i], (unsigned)n);
            } else {
                (void)snprintf(out, len, "%s", tab[i]);
            }
            return;
        }
    }
    (void)snprintf(out, len, "?");
}

/**
 * @brief  一条事件 -> 屏上文字
 */
static void Screen_Event_Text(char *out, size_t len, const log_rec_t *rec)
{
    char     why[40];
    uint32_t arg = (uint32_t)rec->arg;

    switch (rec->code) {
    case LOG_EVT_BOOT:
        (void)snprintf(out, len, "\xBF\xAA\xBB\xFA V%lu.%lu.%lu", (unsigned long)((arg >> 16) & 0xFFU),
                       (unsigned long)((arg >> 8) & 0xFFU), (unsigned long)(arg & 0xFFU));
        break;
    case LOG_EVT_FAULT_SET:
        (void)snprintf(out, len, "%s", (arg < (uint32_t)FAULT_NUM) ? s_fault_name[arg] : "?");
        break;
    case LOG_EVT_FAULT_CLEAR:
        (void)snprintf(out, len, "\xBB\xD6\xB8\xB4:%s", (arg < (uint32_t)FAULT_NUM) ? s_fault_name[arg] : "?");
        break;
    case LOG_EVT_SHOT_ABORTED:
        (void)snprintf(out, len, "\xD6\xD0\xD6\xB9\xD3\xDA %s", (arg < (uint32_t)SHOT_STEP_NUM) ? s_step_name[arg] : "?");
        break;
    case LOG_EVT_FIRE_DENIED:
        Screen_Deny_Text(why, sizeof(why), arg, (uint32_t)FIRE_DENY_FAULT, s_fire_deny, SCREEN_FIRE_DENY_NUM);
        (void)snprintf(out, len, "\xB2\xBB\xC4\xDC\xB7\xA2\xC9\xE4:%s", why);
        break;
    case LOG_EVT_START_DENIED:
        Screen_Deny_Text(why, sizeof(why), arg, (uint32_t)START_DENY_FAULT, s_start_deny, SCREEN_START_DENY_NUM);
        (void)snprintf(out, len, "\xB2\xBB\xC4\xDC\xC6\xF4\xB6\xAF:%s", why);
        break;
    case LOG_EVT_UNLOAD_DENIED:
        Screen_Deny_Text(why, sizeof(why), arg, 0U, s_unload_deny, SCREEN_UNLOAD_DENY_NUM);
        (void)snprintf(out, len, "%s:%s", ((arg & (OPEN_DENY_HOOKED | OPEN_DENY_FORCE_BAD | OPEN_DENY_NOT_UP)) != 0U) ?
                       "\xB2\xBB\xC4\xDC\xB4\xF2\xBF\xAA" : "\xB2\xBB\xC4\xDC\xD0\xB6\xC1\xA6", why);
        break;
    case LOG_EVT_FORCE_FAIL:
        (void)snprintf(out, len, "\xC1\xA6\xB1\xD5\xBB\xB7:%s", (arg < SCREEN_FORCE_ERR_NUM) ? s_force_err[arg] : "?");
        break;
    case LOG_EVT_DEGRADE:
        (void)snprintf(out, len, "%s", (arg == (uint32_t)DART_DEGRADE_FORCE) ?
                       "\xBD\xB5\xBC\xB6:\xB1\xE4\xC1\xA6\xB8\xC4\xD3\xC3\xD4\xA4\xC9\xE8" : "\xBD\xB5\xBC\xB6:Yaw\xB8\xC4\xD3\xC3\xD4\xA4\xC9\xE8");
        break;
    case LOG_EVT_SHOT_RELEASED:
        (void)snprintf(out, len, "\xB5\xDA%lu\xB7\xA2\xD2\xD1\xCA\xCD\xB7\xC5", (unsigned long)arg);
        break;
    case LOG_EVT_MANUAL_RELEASE:
        (void)snprintf(out, len, "\xCA\xD6\xB6\xAF\xB4\xF2\xBF\xAA\xC8\xF6\xB7\xC5\xC6\xF7");
        break;
    case LOG_EVT_UNLOAD_DONE:
        (void)snprintf(out, len, "\xD0\xB6\xC1\xA6\xCD\xEA\xB3\xC9");
        break;
    case LOG_EVT_SAFE_RETREAT:
        (void)snprintf(out, len, "\xB0\xB2\xC8\xAB\xB5\xB5\xD7\xD4\xB6\xAF\xBB\xD8\xCD\xCB");
        break;
    case LOG_EVT_PARK:
        (void)snprintf(out, len, "\xCA\xD5\xBB\xFA\xB1\xBB\xBE\xDC");
        break;
    case LOG_EVT_RESET:
        (void)snprintf(out, len, "%s", (arg == (uint32_t)DART_RESET_IWDG) ? "\xBF\xB4\xC3\xC5\xB9\xB7\xB8\xB4\xCE\xBB" :
                       (arg == (uint32_t)DART_RESET_BROWNOUT) ? "\xC7\xB7\xD1\xB9\xB8\xB4\xCE\xBB" :
                       (arg == (uint32_t)DART_RESET_SOFT) ? "\xC8\xED\xBC\xFE\xB8\xB4\xCE\xBB" : "\xB8\xB4\xCE\xBB\xBC\xFC\xB8\xB4\xCE\xBB");
        break;
    case LOG_EVT_PRESET:
        (void)snprintf(out, len, "\xD7\xD4\xB6\xAF\xC8\xA5\xD4\xA4\xC9\xE8\xB1\xBB\xBE\xDC");
        break;
    default:
        (void)snprintf(out, len, "EVT %u", (unsigned)rec->code);
        break;
    }
}

/**
 * @brief  取掩码中位号最小一条对应的处理办法，与 Screen_Deny_Text 选同一条
 */
static const char *Screen_Deny_Hint(uint32_t mask, uint32_t drop, const char *const *tab, uint8_t num)
{
    uint8_t i;

    if ((mask & ~drop) != 0U) {
        mask &= ~drop;
    }
    for (i = 0U; i < num; i++) {
        if ((mask & (1UL << i)) != 0U) {
            return tab[i];
        }
    }
    return "";
}

/**
 * @brief  被拒或中止事件 -> 怎么办，其它事件返回空串
 */
static const char *Screen_Event_Hint(const log_rec_t *rec)
{
    uint32_t arg = (uint32_t)rec->arg;

    switch (rec->code) {
    case LOG_EVT_FIRE_DENIED:
        return Screen_Deny_Hint(arg, (uint32_t)FIRE_DENY_FAULT, s_fire_hint, SCREEN_FIRE_DENY_NUM);
    case LOG_EVT_START_DENIED:
        return Screen_Deny_Hint(arg, (uint32_t)START_DENY_FAULT, s_start_hint, SCREEN_START_DENY_NUM);
    case LOG_EVT_UNLOAD_DENIED:
        return Screen_Deny_Hint(arg, 0U, s_unload_hint, SCREEN_UNLOAD_DENY_NUM);
    case LOG_EVT_SHOT_ABORTED:
        return s_abort_hint;
    default:
        return "";
    }
}

#endif /* __SCREEN_TEXT_H */
