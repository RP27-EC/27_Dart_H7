/**
 ******************************************************************************
 * @file    screen_frame.h
 * @author  RobotPilots 镖架电控
 * @brief   串口屏 -> 主控 帧格式与解析(纯头文件，无 HAL 依赖)
 * @version V1.2
 * @date    2026-12-10
 ******************************************************************************
 * @attention
 *  1. 与屏工程 Screen/RP27_Dart_Screen.HMI(由 Screen/tools/build_hmi.py 生成)
 *     一一对应，两边修改必须同步，并同时修改 SCREEN_PROTO_VERSION。
 *  2. 帧格式：[0]=0xA6 [1]=CMD [2]=载荷长度 n(<=SCREEN_PAYLOAD_MAX)
 *     [3..2+n]=载荷(int32 小端) [3+n..4+n]=CRC16 低字节在前，覆盖 [0..2+n]。
 *     CRC16-Modbus：反射多项式 0xA001，初值 0xFFFF，无最终异或
 *     (屏端 crcrest 1,0xffff；与 26 国赛屏协议相同)。
 *  3. 按字节流解析，不依赖空闲中断分帧；CRC 或长度错误时丢弃并从下一字节重新找帧头。
 *  4. 页面 ID 与屏工程页面顺序一致：0 start、1 main、2 shot、3 diag、4 rec、
 *     5 chk、6 keybdB、7 sys、8 cover(封面)、9~12 help1~help4(使用说明)。
 *     V4 起 3~5 由上膛/舵机/力控改为故障/记录/检查，0x11~0x13 取消。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */
#ifndef __SCREEN_FRAME_H
#define __SCREEN_FRAME_H

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/
#define SCREEN_PROTO_VERSION     (5U)     /* V5 加 Yaw 记位 */
#define SCREEN_SOF               (0xA6U)  /* 帧头 */
#define SCREEN_HEAD_LEN          (3U)     /* 帧头+CMD+LEN B */
#define SCREEN_PAYLOAD_MAX       (48U)    /* 载荷上限 B */
#define SCREEN_FRAME_MAX         (SCREEN_HEAD_LEN + SCREEN_PAYLOAD_MAX + 2U)
#define SCREEN_SHOT_NUM          (4U)     /* 每局发数 */
#define SCREEN_SHOT_PAYLOAD_LEN  (40U)    /* 0x10 载荷：10 个 int32 */
#define SCREEN_ACT_TEACH_BASE    (10)     /* 0x20 动作 11~14=变力记第1~4发 */
#define SCREEN_ACT_TEACH_ALL     (15)     /* 0x20 动作 15=变力四发都记 */
#define SCREEN_ACT_YAW_TEACH_BASE (30)    /* 0x20 动作 31~34=Yaw记第1~4发 */
#define SCREEN_ACT_YAW_TEACH_ALL (35)     /* 0x20 动作 35=Yaw四发都记 */
#define SCREEN_ACT_PAGE_PREV     (21)     /* 0x20 动作 21=列表上一页 */
#define SCREEN_ACT_PAGE_NEXT     (22)     /* 0x20 动作 22=列表下一页 */

/* Exported types ------------------------------------------------------------*/
/**
 * @brief  屏 -> 主控 命令
 */
typedef enum {
    SCREEN_CMD_PAGE   = 0x01,   /* 进入页面/请求回读，载荷 1B 页面 ID */
    SCREEN_CMD_HB     = 0x02,   /* 心跳，载荷 1B 页面 ID */
    SCREEN_CMD_SHOT   = 0x10,   /* 变力/Yaw 调参，载荷见 screen_shot_t */
    SCREEN_CMD_ACTION = 0x20,   /* 1保存 11~15/31~35记位 21/22翻页 */
} screen_cmd_e;

/**
 * @brief  屏工程页面 ID
 */
typedef enum {
    SCREEN_PAGE_START = 0,      /* 开机 */
    SCREEN_PAGE_MAIN,           /* 总览/导航 */
    SCREEN_PAGE_SHOT,           /* 变力 / Yaw 调参 */
    SCREEN_PAGE_DIAG,           /* 当前故障 */
    SCREEN_PAGE_REC,            /* 最近记录 */
    SCREEN_PAGE_CHK,            /* 赛前检查 */
    SCREEN_PAGE_KEYBD,          /* 系统键盘 */
    SCREEN_PAGE_SYS,            /* 系统 / 存储 */
    SCREEN_PAGE_COVER,          /* 封面：累计测试次数 */
    SCREEN_PAGE_HELP1,          /* 说明：遥控器 */
    SCREEN_PAGE_HELP2,          /* 说明：操作流程 */
    SCREEN_PAGE_HELP3,          /* 说明：串口屏 */
    SCREEN_PAGE_HELP4,          /* 说明：安全规则 */
    SCREEN_PAGE_NUM,            /* 页面总数 */
} screen_page_e;

/**
 * @brief  一帧(解析后)
 */
typedef struct {
    uint8_t cmd;                           /* screen_cmd_e */
    uint8_t len;                           /* 载荷长度 B */
    uint8_t payload[SCREEN_PAYLOAD_MAX];   /* 载荷 */
} screen_frame_t;

/**
 * @brief  0x10 载荷：变力 / Yaw 调参，最终值 = 单发 + ALL
 */
typedef struct {
    int32_t yaw_cmm[SCREEN_SHOT_NUM];   /* 第 1~4 发 Yaw 0.01mm */
    int32_t ten_cmm[SCREEN_SHOT_NUM];    /* 第 1~4 发变力 0.01mm */
    int32_t yaw_all_cmm;                /* Yaw 整体偏置 0.01mm */
    int32_t ten_all_cmm;                 /* 变力整体偏置 0.01mm */
} screen_shot_t;

/**
 * @brief  字节流解析器
 */
typedef struct {
    uint8_t  buf[SCREEN_FRAME_MAX];   /* 帧缓冲 */
    uint8_t  idx;                     /* 已收字节数 */
    uint8_t  need;                    /* 本帧总长，0=未知 */
    uint32_t crc_err;                 /* CRC 错误帧数 */
    uint32_t len_err;                 /* 长度非法帧数 */
    uint32_t ok;                      /* 有效帧数 */
} screen_parser_t;

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  CRC16-Modbus(反射 0xA001，初值 0xFFFF)
 */
static inline uint16_t Screen_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  bit;

    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 1U) ? (uint16_t)((crc >> 1) ^ 0xA001U) : (uint16_t)(crc >> 1);
        }
    }
    return crc;
}

/**
 * @brief  读小端 int32
 */
static inline int32_t Screen_Get_I32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                     ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/**
 * @brief  组一帧(供上位机检查与调试构造请求)
 * @retval 帧总长；载荷超长返回 0
 */
static inline uint16_t Screen_Pack(uint8_t *out, uint8_t cmd, const uint8_t *payload, uint8_t len)
{
    uint16_t crc;
    uint8_t  i;

    if (len > SCREEN_PAYLOAD_MAX) {
        return 0U;
    }
    out[0] = SCREEN_SOF;
    out[1] = cmd;
    out[2] = len;
    for (i = 0U; i < len; i++) {
        out[SCREEN_HEAD_LEN + i] = payload[i];
    }
    crc = Screen_Crc16(out, (uint16_t)(SCREEN_HEAD_LEN + len));
    out[SCREEN_HEAD_LEN + len] = (uint8_t)(crc & 0xFFU);
    out[SCREEN_HEAD_LEN + len + 1U] = (uint8_t)(crc >> 8);
    return (uint16_t)(SCREEN_HEAD_LEN + len + 2U);
}

/**
 * @brief  解析器复位(统计量保留)
 */
static inline void Screen_Parser_Reset(screen_parser_t *ps)
{
    ps->idx = 0U;
    ps->need = 0U;
}

/**
 * @brief  丢弃前 n 字节，并从剩余字节中的下一个帧头处继续
 * @note   错帧或已处理帧后面可能夹着下一帧的开头，不能整段丢弃
 */
static inline void Screen_Parser_Drop(screen_parser_t *ps, uint8_t n)
{
    uint8_t i;
    uint8_t k = 0U;

    for (i = n; i < ps->idx; i++) {
        if ((k == 0U) && (ps->buf[i] != SCREEN_SOF)) {
            continue;
        }
        ps->buf[k++] = ps->buf[i];
    }
    ps->idx = k;
    ps->need = 0U;
}

/**
 * @brief  送入一个字节
 * @param  fr 输出：完整有效帧
 * @retval true 本字节使一帧完整且 CRC 正确
 * @note   缓冲内剩余的完整帧要等下一个字节送入时才输出
 */
static inline bool Screen_Parser_Feed(screen_parser_t *ps, uint8_t b, screen_frame_t *fr)
{
    uint16_t crc;
    uint8_t  i;

    if ((ps->idx == 0U) && (b != SCREEN_SOF)) {
        return false;
    }
    ps->buf[ps->idx++] = b;
    for (;;) {
        if ((ps->need == 0U) && (ps->idx >= SCREEN_HEAD_LEN)) {
            if (ps->buf[2] > SCREEN_PAYLOAD_MAX) {
                ps->len_err++;
                Screen_Parser_Drop(ps, 1U);
                continue;
            }
            ps->need = (uint8_t)(SCREEN_HEAD_LEN + ps->buf[2] + 2U);
        }
        if ((ps->need == 0U) || (ps->idx < ps->need)) {
            return false;
        }
        crc = Screen_Crc16(ps->buf, (uint16_t)(ps->need - 2U));
        if ((ps->buf[ps->need - 2U] != (uint8_t)(crc & 0xFFU)) ||
            (ps->buf[ps->need - 1U] != (uint8_t)(crc >> 8))) {
            ps->crc_err++;
            Screen_Parser_Drop(ps, 1U);
            continue;
        }
        fr->cmd = ps->buf[1];
        fr->len = ps->buf[2];
        for (i = 0U; i < fr->len; i++) {
            fr->payload[i] = ps->buf[SCREEN_HEAD_LEN + i];
        }
        ps->ok++;
        Screen_Parser_Drop(ps, ps->need);
        return true;
    }
}

/**
 * @brief  解出 0x10 载荷
 * @retval false 长度不符
 */
static inline bool Screen_Decode_Shot(const screen_frame_t *fr, screen_shot_t *sh)
{
    uint8_t i;

    if ((fr->cmd != SCREEN_CMD_SHOT) || (fr->len != SCREEN_SHOT_PAYLOAD_LEN)) {
        return false;
    }
    for (i = 0U; i < SCREEN_SHOT_NUM; i++) {
        sh->yaw_cmm[i] = Screen_Get_I32(&fr->payload[4U * i]);
        sh->ten_cmm[i]  = Screen_Get_I32(&fr->payload[16U + 4U * i]);
    }
    sh->yaw_all_cmm = Screen_Get_I32(&fr->payload[32]);
    sh->ten_all_cmm  = Screen_Get_I32(&fr->payload[36]);
    return true;
}

#endif /* __SCREEN_FRAME_H */
