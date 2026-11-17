/**
 ******************************************************************************
 * @file    led.c
 * @author  RobotPilots 镖架电控
 * @brief   状态指示灯(妙板板载单颗 WS2812)
 * @version V0.9
 * @date    2026-11-12
 ******************************************************************************
 * @attention
 *  Led_Set 与 Led_Flush 只在 LedTask 中调用，单写者，不需要加锁。
 *  亮度由 DART_RGB_BRIGHTNESS 统一缩放。
 *
 * Copyright 2026 RobotPilots
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "led.h"
#include "drv_ws2812.h"

/* Private typedef -----------------------------------------------------------*/
/**
 * @brief  颜色分量开关(1=该分量按亮度点亮)
 */
typedef struct {
    uint8_t r;   /* 红分量开关 */
    uint8_t g;   /* 绿分量开关 */
    uint8_t b;   /* 蓝分量开关 */
} led_rgb_mask_t;

/* Private variables ---------------------------------------------------------*/
static const led_rgb_mask_t s_color_mask[LED_COLOR_NUM] = {
    [LED_COLOR_OFF]    = { 0U, 0U, 0U },
    [LED_COLOR_RED]    = { 1U, 0U, 0U },
    [LED_COLOR_GREEN]  = { 0U, 1U, 0U },
    [LED_COLOR_BLUE]   = { 0U, 0U, 1U },
    [LED_COLOR_YELLOW] = { 1U, 1U, 0U },
};

static led_color_e s_color = LED_COLOR_OFF;  /* 当前颜色 */
static bool        s_on    = false;          /* 当前是否点亮 */

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  指示灯初始化：熄灭
 * @param  无
 * @retval 无
 * @note   在 MX_SPI6_Init 之后调用
 */
void Led_Init(void)
{
    s_color = LED_COLOR_OFF;
    s_on = false;
    Led_Flush();
}

/**
 * @brief  设置指示灯颜色与亮灭(不立即发送)
 * @param  color 颜色
 * @param  on    true 点亮；false 熄灭(用于闪烁的灭相)
 * @retval 无
 */
void Led_Set(led_color_e color, bool on)
{
    if (color >= LED_COLOR_NUM) {
        color = LED_COLOR_OFF;
    }
    s_color = color;
    s_on = on;
}

/**
 * @brief  把当前颜色发送到 WS2812
 * @param  无
 * @retval 无
 */
void Led_Flush(void)
{
    const led_rgb_mask_t *mask = &s_color_mask[s_color];
    uint8_t level = s_on ? (uint8_t)DART_RGB_BRIGHTNESS : 0U;

    (void)WS2812_Write((uint8_t)(mask->r * level),
                       (uint8_t)(mask->g * level),
                       (uint8_t)(mask->b * level));
}
