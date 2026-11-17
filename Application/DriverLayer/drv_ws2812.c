/**
 ******************************************************************************
 * @file    drv_ws2812.c
 * @author  RobotPilots 镖架电控
 * @brief   妙板板载 WS2812 驱动实现(SPI6 阻塞发送)
 * @version V0.9
 * @date    2026-11-12
 ******************************************************************************
 * @attention
 *  编码方式与时序见 drv_ws2812.h。发送失败只计数，颜色保持上一次成功写入
 *  的值(WS2812 自身会锁存)，由调用方下一周期重发。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_ws2812.h"

/* Private macro -------------------------------------------------------------*/
#define WS2812_CODE_0        (0x60U)   /* 0 码，高 2 个 SPI 位 */
#define WS2812_CODE_1        (0x78U)   /* 1 码，高 4 个 SPI 位 */
#define WS2812_BITS          (24U)     /* GRB 共 24 位 */
#define WS2812_FRAME_LEN     (WS2812_BITS + 1U)  /* 含 0x00 尾字节 */
#define WS2812_TX_TIMEOUT_MS (2U)      /* 25 B 约 33 µs */

/* Private variables ---------------------------------------------------------*/
extern SPI_HandleTypeDef hspi6;

static uint8_t s_frame[WS2812_FRAME_LEN];  /* SPI 发送缓冲 */

/* Exported variables --------------------------------------------------------*/
volatile drv_ws2812_stat_t g_ws2812_stat;  /* WS2812 发送统计 */

/* Private functions ---------------------------------------------------------*/
/**
 * @brief  把 1 个颜色分量编码为 8 个 SPI 字节(高位先发)
 * @param  dst   输出缓冲，至少 8 字节
 * @param  value 颜色分量 0~255
 * @retval 无
 */
static void WS2812_Encode(uint8_t *dst, uint8_t value)
{
    uint8_t bit_index;

    for (bit_index = 0U; bit_index < 8U; bit_index++) {
        dst[bit_index] = ((value & (0x80U >> bit_index)) != 0U) ? WS2812_CODE_1 : WS2812_CODE_0;
    }
}

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  写入板载 WS2812 颜色
 * @param  red   红色分量 0~255
 * @param  green 绿色分量 0~255
 * @param  blue  蓝色分量 0~255
 * @retval HAL_OK 已发出；其他值为 HAL 错误，颜色未更新
 * @note   阻塞约 33 µs，只能在任务中调用
 */
HAL_StatusTypeDef WS2812_Write(uint8_t red, uint8_t green, uint8_t blue)
{
    HAL_StatusTypeDef ret;

    /* WS2812 数据顺序为 GRB */
    WS2812_Encode(&s_frame[0], green);
    WS2812_Encode(&s_frame[8], red);
    WS2812_Encode(&s_frame[16], blue);
    s_frame[WS2812_BITS] = 0x00U;

    ret = HAL_SPI_Transmit(&hspi6, s_frame, (uint16_t)WS2812_FRAME_LEN, WS2812_TX_TIMEOUT_MS);
    if (ret == HAL_OK) {
        g_ws2812_stat.tx_ok++;
    } else {
        g_ws2812_stat.tx_fail++;
    }
    return ret;
}
