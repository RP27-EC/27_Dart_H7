/**
 ******************************************************************************
 * @file    rp_log_port.h
 * @brief   RP_Log 的妙板串口后端(USART10 TX DMA)
 * @attention
 *  日志线程调用 RP_Log_Port_Work()，不要直接调用 g_rp_log.work()。
 *  这样串口忙时日志留在队头，顺序不会被打乱。
 ******************************************************************************
 */
#ifndef __RP_LOG_PORT_H
#define __RP_LOG_PORT_H

#include <stdint.h>

void RP_Log_Port_Work(void);
uint8_t RP_Log_Port_Is_Idle(void);

#endif /* __RP_LOG_PORT_H */
