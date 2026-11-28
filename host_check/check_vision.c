/**
 * @file    check_vision.c
 * @brief   上位机纯逻辑检查：vision_frame.c 的编解码、CRC、拆包粘包与重同步
 * @note    帧格式 V0 为电控侧预留，未与视觉组约定；结论只表示"逻辑符合预期"。
 */
#include <stdio.h>
#include <string.h>
#include "vision_frame.h"
#include "crc.h"

static int s_fail = 0;
static int s_pass = 0;

#define CHECK(cond, msg)                                              \
    do {                                                              \
        if (cond) { s_pass++; }                                       \
        else { s_fail++; printf("  [FAIL] %s (line %d)\n", msg, __LINE__); } \
    } while (0)

static vision_rx_t s_got[8];
static int s_got_n = 0;

static void On_Frame(void *ctx, const vision_rx_t *rx)
{
    (void)ctx;
    if (s_got_n < 8) {
        s_got[s_got_n++] = *rx;
    }
}

static void Make(uint8_t seq, float err, uint8_t found, uint8_t out[VISION_RX_LEN])
{
    vision_rx_t rx;

    rx.seq = seq;
    rx.yaw_err_deg = err;
    rx.found = found;
    Vision_Encode_Rx(&rx, out);
}

int main(void)
{
    vision_parser_t p;
    uint8_t f1[VISION_RX_LEN];
    uint8_t f2[VISION_RX_LEN];
    uint8_t stream[64];
    uint8_t tx[VISION_TX_LEN];
    vision_tx_t st;
    uint32_t i;
    uint32_t n;

    printf("1. 单帧往返\n");
    Vision_Parser_Init(&p);
    Make(7U, -1.25f, 1U, f1);
    Vision_Parser_Feed(&p, f1, VISION_RX_LEN, On_Frame, NULL);
    CHECK((s_got_n == 1) && (s_got[0].seq == 7U) && (s_got[0].yaw_err_deg == -1.25f) && (s_got[0].found == 1U),
          "应解出一帧且字段一致");

    printf("2. 前导垃圾 + 两帧粘包 + 逐字节拆包\n");
    Vision_Parser_Init(&p);
    s_got_n = 0;
    Make(1U, 0.5f, 1U, f1);
    Make(2U, 3.0f, 0U, f2);
    n = 0U;
    stream[n++] = 0x00U;
    stream[n++] = VISION_SOF;   /* 假 SOF */
    stream[n++] = 0x12U;
    memcpy(&stream[n], f1, VISION_RX_LEN);
    n += VISION_RX_LEN;
    memcpy(&stream[n], f2, VISION_RX_LEN);
    n += VISION_RX_LEN;
    for (i = 0U; i < n; i++) {
        Vision_Parser_Feed(&p, &stream[i], 1U, On_Frame, NULL);
    }
    CHECK((s_got_n == 2) && (s_got[0].seq == 1U) && (s_got[1].seq == 2U) && (s_got[1].found == 0U),
          "垃圾字节后应重同步并依次解出两帧");

    printf("3. CRC 错误丢弃\n");
    Vision_Parser_Init(&p);
    s_got_n = 0;
    Make(3U, 1.0f, 1U, f1);
    f1[5] ^= 0x01U;             /* 改数据：CRC16 错 */
    Vision_Parser_Feed(&p, f1, VISION_RX_LEN, On_Frame, NULL);
    CHECK((s_got_n == 0) && (p.crc16_err == 1U), "CRC16 错应丢弃并计数");
    Make(4U, 1.0f, 1U, f1);
    f1[1] ^= 0x01U;             /* 改 seq：CRC8 错 */
    Vision_Parser_Feed(&p, f1, VISION_RX_LEN, On_Frame, NULL);
    CHECK((s_got_n == 0) && (p.crc8_err >= 1U), "CRC8 错应丢弃并计数");
    Make(5U, 2.0f, 1U, f1);
    Vision_Parser_Feed(&p, f1, VISION_RX_LEN, On_Frame, NULL);
    CHECK((s_got_n == 1) && (s_got[0].seq == 5U), "错误帧之后的正确帧应正常解出");

    printf("4. 状态回传帧\n");
    st.mode = 2U;
    st.step = 11U;
    st.shot_no = 3U;
    st.gate = 3U;
    st.target = 3U;
    st.aim = 1U;
    st.yaw_deg = 15.8f;
    Vision_Encode_Tx(&st, 9U, tx);
    CHECK((tx[0] == VISION_SOF) && (tx[1] == 9U) && (Verify_CRC8_Check_Sum(tx, 3U) != 0U) &&
          (Verify_CRC16_Check_Sum(tx, VISION_TX_LEN) != 0U), "回传帧头尾校验应正确");
    CHECK((tx[3] == 2U) && (tx[4] == 11U) && (tx[5] == 3U) && (tx[8] == 1U) && (tx[9] == 0U),
          "回传字段位置应与文档一致");

    printf("\n结果：通过 %d，失败 %d\n", s_pass, s_fail);
    return (s_fail == 0) ? 0 : 1;
}
