/**
 * host_check：screen_frame.h 串口屏帧解析检查。
 * 只验证纯逻辑，不代表串口屏链路或实机通过。
 */
#include <stdio.h>
#include <string.h>
#include "screen_frame.h"

static int s_fail = 0;

#define CHECK(cond, msg)                                              \
    do {                                                              \
        if (cond) {                                                   \
            printf("  [OK]   %s\n", msg);                             \
        } else {                                                      \
            printf("  [FAIL] %s (line %d)\n", msg, __LINE__);         \
            s_fail++;                                                 \
        }                                                             \
    } while (0)

static screen_frame_t s_last;

static int Feed_All(screen_parser_t *p, const uint8_t *buf, uint16_t len)
{
    int frames = 0;
    uint16_t i;

    for (i = 0U; i < len; i++) {
        if (Screen_Parser_Feed(p, buf[i], &s_last)) {
            frames++;
        }
    }
    return frames;
}

static void Put_I32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;

    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u >> 16);
    p[3] = (uint8_t)(u >> 24);
}

/* 按屏端 b_apply 的指令顺序组 0x10 载荷：Yaw1~4、变力1~4、Yaw ALL、变力 ALL */
static uint16_t Make_Shot(uint8_t *frame)
{
    const int32_t v[10] = { 1580, 1575, -20, 1600, 4786247, 4700000, 0, 5000000, -15, -3000 };
    uint8_t pl[SCREEN_SHOT_PAYLOAD_LEN];
    int i;

    for (i = 0; i < 10; i++) {
        Put_I32(&pl[4 * i], v[i]);
    }
    return Screen_Pack(frame, SCREEN_CMD_SHOT, pl, SCREEN_SHOT_PAYLOAD_LEN);
}

int main(void)
{
    const uint8_t check_str[] = "123456789";
    uint8_t frame[SCREEN_FRAME_MAX];
    uint8_t frame2[SCREEN_FRAME_MAX];
    uint8_t buf[256];
    uint16_t n, n2, k;
    uint8_t pg = SCREEN_PAGE_SHOT;
    screen_parser_t p;
    screen_shot_t sh;

    printf("1. CRC16-Modbus 标准校验值\n");
    CHECK(Screen_Crc16(check_str, 9U) == 0x4B37U, "\"123456789\" 应为 0x4B37");

    printf("2. 页面帧与屏端字节一致\n");
    n = Screen_Pack(frame, SCREEN_CMD_PAGE, &pg, 1U);
    /* 屏端：printh A6 01 01 02，再 prints crcval,2(低字节在前) */
    {
        uint16_t crc = Screen_Crc16(frame, 4U);
        CHECK((n == 6U) && (frame[0] == 0xA6U) && (frame[1] == 0x01U) && (frame[2] == 0x01U) && (frame[3] == 0x02U),
              "页面帧头 A6 01 01 02，总长 6 B");
        CHECK((frame[4] == (uint8_t)crc) && (frame[5] == (uint8_t)(crc >> 8)), "CRC 低字节在前");
    }
    memset(&p, 0, sizeof(p));
    CHECK(Feed_All(&p, frame, n) == 1, "完整页面帧解析出 1 帧");
    CHECK((s_last.cmd == SCREEN_CMD_PAGE) && (s_last.len == 1U) && (s_last.payload[0] == 2U), "命令/长度/页面 ID 正确");

    printf("2b. 屏端预先算好 CRC 的固定帧\n");
    {
        /* 与 build_hmi.py 生成的 printh 逐字节相同 */
        const uint8_t undo[] = {0xA6U, 0x01U, 0x01U, 0x02U, 0xF3U, 0x3DU};
        const uint8_t t_yaw[] = {0xA6U, 0x20U, 0x04U, 0x23U, 0x00U, 0x00U, 0x00U, 0x20U, 0x2EU};
        const uint8_t t_ten[] = {0xA6U, 0x20U, 0x04U, 0x0FU, 0x00U, 0x00U, 0x00U, 0x28U, 0xBEU};

        memset(&p, 0, sizeof(p));
        CHECK((Feed_All(&p, undo, sizeof(undo)) == 1) && (s_last.payload[0] == SCREEN_PAGE_SHOT), "撤销");
        CHECK((Feed_All(&p, t_yaw, sizeof(t_yaw)) == 1) && (s_last.payload[0] == SCREEN_ACT_YAW_TEACH_ALL), "记Yaw");
        CHECK((Feed_All(&p, t_ten, sizeof(t_ten)) == 1) && (s_last.payload[0] == SCREEN_ACT_TEACH_ALL), "记变力");
    }

    printf("3. 0x10 调参帧往返\n");
    n = Make_Shot(frame);
    CHECK(n == 45U, "调参帧 3+40+2=45 B");
    CHECK(frame[2] == 0x28U, "LEN 字段 0x28(屏端 printh A6 10 28)");
    memset(&p, 0, sizeof(p));
    CHECK(Feed_All(&p, frame, n) == 1, "解析出 1 帧");
    CHECK(Screen_Decode_Shot(&s_last, &sh), "载荷长度通过");
    CHECK((sh.yaw_cmm[0] == 1580) && (sh.yaw_cmm[2] == -20) && (sh.yaw_cmm[3] == 1600), "Yaw 第 1/3/4 发(含负数)");
    CHECK((sh.ten_cmm[0] == 4786247) && (sh.ten_cmm[3] == 5000000), "变力第 1/4 发");
    CHECK((sh.yaw_all_cmm == -15) && (sh.ten_all_cmm == -3000), "ALL 偏置(负数)");

    printf("4. 错误帧\n");
    memcpy(buf, frame, n);
    buf[10] ^= 0x01U;
    memset(&p, 0, sizeof(p));
    CHECK(Feed_All(&p, buf, n) == 0, "改 1 位后不出帧");
    CHECK(p.crc_err == 1U, "计 1 次 CRC 错误");
    {
        screen_frame_t bad = s_last;
        bad.len = 36U;
        CHECK(!Screen_Decode_Shot(&bad, &sh), "0x10 载荷长度不符被拒");
    }
    buf[0] = 0xA6U;
    buf[1] = 0x10U;
    buf[2] = 200U;
    memset(&p, 0, sizeof(p));
    CHECK(Feed_All(&p, buf, 3U) == 0, "LEN 超上限不出帧");
    CHECK(p.len_err == 1U, "计 1 次长度错误");

    printf("5. 粘包、垃圾字节、错帧后重同步\n");
    n = Make_Shot(frame);
    n2 = Screen_Pack(frame2, SCREEN_CMD_HB, &pg, 1U);
    k = 0U;
    buf[k++] = 0x00U;
    buf[k++] = 0xFFU;
    buf[k++] = 0xFFU;                      /* 屏偶发的 FF 垃圾 */
    memcpy(&buf[k], frame2, n2);
    k = (uint16_t)(k + n2);
    memcpy(&buf[k], frame, n);
    k = (uint16_t)(k + n);
    memcpy(&buf[k], frame2, n2);
    k = (uint16_t)(k + n2);
    memset(&p, 0, sizeof(p));
    CHECK(Feed_All(&p, buf, k) == 3, "垃圾 + 心跳 + 调参 + 心跳 解析出 3 帧");

    /* 半截帧后紧跟完整帧：半截帧的 CRC 位置会读到下一帧字节，重同步后应找回下一帧 */
    k = 0U;
    memcpy(&buf[k], frame, 20U);
    k = (uint16_t)(k + 20U);
    memcpy(&buf[k], frame, n);
    k = (uint16_t)(k + n);
    memcpy(&buf[k], frame2, n2);
    k = (uint16_t)(k + n2);
    memset(&p, 0, sizeof(p));
    {
        int got = Feed_All(&p, buf, k);
        CHECK(got >= 1, "半截帧之后至少找回 1 帧");
        CHECK(p.crc_err >= 1U, "半截帧计入 CRC 错误");
        printf("         (找回 %d 帧；剩余完整帧在下一字节到来时输出)\n", got);
    }

    printf("\n%s：%d 项失败\n", s_fail ? "未通过" : "全部通过", s_fail);
    return s_fail ? 1 : 0;
}
