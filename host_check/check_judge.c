/**
 * @file    check_judge.c
 * @brief   上位机纯逻辑检查：judge_frame.c 拼帧、校验、重同步、解码与许可判定
 * @note    帧用协议附录同款 CRC(crc.c)组装；结论只表示"逻辑符合预期"，不代表裁判联调通过。
 */
#include <stdio.h>
#include <string.h>
#include "judge_frame.h"
#include "crc.h"

static int s_fail = 0;
static int s_pass = 0;
#define CHECK(cond, msg) do { if (cond) { s_pass++; } else { s_fail++; \
    printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } } while (0)

static judge_data_t s_d;
static uint32_t s_now;
static int s_frames;

static void On_Frame(void *ctx, uint16_t cmd, const uint8_t *data, uint16_t len)
{
    (void)ctx;
    s_frames++;
    (void)Judge_Decode(&s_d, cmd, data, len, s_now);
}

/* 组装一帧，返回总长 */
static uint16_t Build(uint8_t *out, uint16_t cmd, const uint8_t *data, uint16_t len, uint8_t seq)
{
    out[0] = JUDGE_SOF;
    out[1] = (uint8_t)(len & 0xFFU);
    out[2] = (uint8_t)(len >> 8);
    out[3] = seq;
    Append_CRC8_Check_Sum(out, 5U);
    out[5] = (uint8_t)(cmd & 0xFFU);
    out[6] = (uint8_t)(cmd >> 8);
    memcpy(&out[7], data, len);
    Append_CRC16_Check_Sum(out, (uint32_t)(9U + len));
    return (uint16_t)(9U + len);
}

int main(void)
{
    judge_parser_t p;
    judge_permit_cfg_t cfg = { 1000U, 2500U, 1000U, 2500U, true };
    uint8_t stream[512];
    uint16_t n = 0U;
    uint16_t i;
    uint8_t status[11] = { 0x41, 0x2C, 0x01, 0, 0, 0, 0, 0, 0, 0, 0 };  /* 类型1 阶段4 剩300s */
    uint8_t dart_cmd[6] = { 0x00, 0x00, 0x10, 0x00, 0x20, 0x00 };       /* 已开启 */
    uint8_t dart_info[3] = { 15, 0x42, 0x00 };   /* 剩 15s；命中2，计次0，选定1 */
    uint8_t robot[17] = { 8 };

    memset(&s_d, 0, sizeof(s_d));
    s_now = 1000U;

    printf("1. 拼帧、粘包、半包、垃圾字节\n");
    Judge_Parser_Init(&p);
    stream[n++] = 0x11; stream[n++] = 0xA5; stream[n++] = 0x22;   /* 垃圾，含假 SOF */
    n = (uint16_t)(n + Build(&stream[n], JUDGE_CMD_GAME_STATUS, status, 11U, 1U));
    n = (uint16_t)(n + Build(&stream[n], JUDGE_CMD_DART_CMD, dart_cmd, 6U, 2U));
    n = (uint16_t)(n + Build(&stream[n], JUDGE_CMD_DART_INFO, dart_info, 3U, 3U));
    n = (uint16_t)(n + Build(&stream[n], JUDGE_CMD_ROBOT_STATUS, robot, 17U, 4U));
    for (i = 0U; i < n; i = (uint16_t)(i + 7U)) {   /* 每次喂 7 字节 */
        Judge_Parser_Feed(&p, &stream[i], (uint16_t)(((n - i) < 7U) ? (n - i) : 7U), On_Frame, NULL);
    }
    CHECK((s_frames == 4) && (p.frames_ok == 4U), "4 帧应全部解出");
    CHECK((s_d.game_type == 1U) && (s_d.game_progress == 4U) && (s_d.stage_remain_s == 300U), "0x0001 解码");
    CHECK((s_d.gate_raw == 0U) && (s_d.target_change_s == 16U) && (s_d.launch_cmd_s == 32U), "0x020A 解码");
    CHECK((s_d.dart_remain_s == 15U) && (s_d.last_hit == 2U) && (s_d.target_sel == 1U), "0x0105 位段解码");
    CHECK(s_d.robot_id == 8U, "0x0201 robot_id");

    printf("2. CRC 错误与重同步\n");
    n = Build(stream, JUDGE_CMD_DART_CMD, dart_cmd, 6U, 5U);
    stream[8] ^= 0xFFU;                                   /* 破坏 data */
    n = (uint16_t)(n + Build(&stream[n], JUDGE_CMD_DART_CMD, dart_cmd, 6U, 6U));
    s_frames = 0;
    Judge_Parser_Feed(&p, stream, n, On_Frame, NULL);
    CHECK((s_frames == 1) && (p.crc16_err == 1U), "坏帧丢弃，后面的好帧仍解出");
    n = Build(stream, JUDGE_CMD_DART_CMD, dart_cmd, 6U, 7U);
    stream[4] ^= 0x01U;                                   /* 破坏帧头 CRC8 */
    s_frames = 0;
    Judge_Parser_Feed(&p, stream, n, On_Frame, NULL);
    CHECK((s_frames == 0) && (p.crc8_err >= 1U) && (p.len == 0U), "帧头错误不解码并清空");
    stream[0] = JUDGE_SOF; stream[1] = 0xFF; stream[2] = 0x00; stream[3] = 0;
    Append_CRC8_Check_Sum(stream, 5U);
    Judge_Parser_Feed(&p, stream, 5U, On_Frame, NULL);
    CHECK(p.len_err == 1U, "data 长度超限丢弃");

    printf("3. 许可判定\n");
    s_now = 1100U;
    CHECK(Judge_Permit_Eval(&s_d, &cfg, s_now) == 0U, "比赛中、全开、有剩余时间应允许");
    s_d.gate_raw = JUDGE_GATE_RAW_MOVING;
    CHECK((Judge_Permit_Eval(&s_d, &cfg, s_now) & JUDGE_DENY_GATE) != 0U, "开关中应拒绝");
    s_d.gate_raw = JUDGE_GATE_RAW_OPEN;
    s_d.game_progress = 3U;
    CHECK((Judge_Permit_Eval(&s_d, &cfg, s_now) & JUDGE_DENY_NOT_RUN) != 0U, "五秒倒计时应拒绝");
    s_d.game_progress = 4U;
    s_d.dart_remain_s = 0U;
    CHECK((Judge_Permit_Eval(&s_d, &cfg, s_now) & JUDGE_DENY_REMAIN) != 0U, "剩余时间 0 应拒绝");
    cfg.require_remain = false;
    CHECK(Judge_Permit_Eval(&s_d, &cfg, s_now) == 0U, "关闭剩余时间条件后允许");
    cfg.require_remain = true;
    s_d.dart_remain_s = 15U;
    CHECK((Judge_Permit_Eval(&s_d, &cfg, s_now + 1500U) & JUDGE_DENY_GATE_DATA) != 0U, "0x020A 陈旧应拒绝");
    CHECK((Judge_Permit_Eval(&s_d, &cfg, s_now + 3000U) & JUDGE_DENY_OFFLINE) != 0U, "超时离线应拒绝");
    {
        judge_data_t empty;
        memset(&empty, 0, sizeof(empty));
        CHECK(Judge_Permit_Eval(&empty, &cfg, 0U) ==
              (JUDGE_DENY_OFFLINE | JUDGE_DENY_STATUS | JUDGE_DENY_GATE_DATA | JUDGE_DENY_INFO_DATA),
              "未收到任何帧时全部拒绝");
    }

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
