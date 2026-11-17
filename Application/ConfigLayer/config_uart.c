/**
 ******************************************************************************
 * @file    config_uart.c
 * @author  RobotPilots 镖架电控
 * @brief   串口接收回调路由(覆盖 drv_uart.c 中的弱定义)
 * @version V0.8
 * @date    2026-11-11
 ******************************************************************************
 * @attention
 *  妙板分配：UART5 -> DBUS 遥控；USART1 -> 串口屏；
 *  UART7 -> 裁判系统；UART8(扩展 IO) -> 2.4G DL20(仅测试)。
 *  V1.0 起二者各占一路串口，可同时启用。
 *  全部运行在串口/DMA 中断上下文，只做解析/拷贝，不做控制，
 *  不得调用 FreeRTOS API(DMA 中断优先级 0，见 drv_uart.h)。
 *
 * Copyright 2026 RobotPilots
 *
 * 修改日志：
 *  V0.2 2026-11-02 接入镖架各协议桩
 *  V0.8 2026-11-11 移植妙板：USART3->UART5，2.4G 由 USART1 移到 UART7
 *  V1.0 2026-11-16 接扩展板：2.4G 移到 UART8，裁判独占 UART7
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "config_uart.h"
#include "rc_sensor.h"
#include "drv_uart.h"
#include "dart_config.h"
#include "judge_protocol.h"
#include "screen_protocol.h"
#include "link24g_protocol.h"

/* Private macro -------------------------------------------------------------*/
#define DBUS_FRAME_LEN    (18U)   /* DBUS 一帧字节数 */

/* Exported functions --------------------------------------------------------*/
/**
 * @brief  UART5 接收：遥控器 DBUS
 * @param  rxBuf DMA 缓冲
 * @param  len   本次实际收到字节数
 * @note   只接受恰好 18 字节的一帧，与 C 板双缓冲版本的判定一致
 */
void UART5_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
    if (len != DBUS_FRAME_LEN) {
        return;
    }
    rc_sensor.update(&rc_sensor, rxBuf);
    rc_sensor.check(&rc_sensor);
}

/**
 * @brief  USART1 接收：串口屏
 * @param  rxBuf DMA 缓冲
 * @param  len   本次实际收到字节数
 */
void USART1_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
    Screen_Rx(rxBuf, len);
}

/**
 * @brief  UART7 接收：裁判系统
 * @param  rxBuf DMA 缓冲
 * @param  len   本次实际收到字节数
 */
void UART7_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
#if DART_JUDGE_ENABLE
    Judge_Rx(rxBuf, len);
#else
    (void)rxBuf;
    (void)len;
#endif
}

/**
 * @brief  UART8 接收：2.4G DL20(测试)
 * @param  rxBuf DMA 缓冲
 * @param  len   本次实际收到字节数
 */
void UART8_rxDataHandler(uint8_t *rxBuf, uint16_t len)
{
#if DART_LINK24G_ENABLE
    Link24g_Rx(rxBuf, len);
#else
    (void)rxBuf;
    (void)len;
#endif
}
