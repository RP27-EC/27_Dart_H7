/**
 * @file    dart_config.h(host_check 覆盖层)
 * @brief   只给 check_fsm / check_feeder 用：先包含固件的 dart_config.h，再
 *          1. 把供弹标定开关视为 1，使第 2~4 发送镖勾镖流程可在上位机走通；
 *          2. 给供弹舵机换成互不相同的脉宽，便于区分降/升、放行/挡回。
 * @note    固件配置不受影响；编译时 -I host_check/overlay 必须排在
 *          -I Application/ConfigLayer 之前。
 */
#ifndef __HOST_OVERLAY_DART_CONFIG_H
#define __HOST_OVERLAY_DART_CONFIG_H

#include "../../Application/ConfigLayer/dart_config.h"

/* 定义 HOST_FEEDER_UNCAL 时保留固件的"未标定"，检查人工装镖单发 */
#ifndef HOST_FEEDER_UNCAL
#undef DART_FEEDER_CALIBRATED
#define DART_FEEDER_CALIBRATED (1)
#endif

#undef FEEDER_LIFT_A_PULSE_HOME
#undef FEEDER_LIFT_A_PULSE_DOWN
#undef FEEDER_LIFT_B_PULSE_HOME
#undef FEEDER_LIFT_B_PULSE_DOWN
#undef FEEDER_STOP_PULSE_LOCK
#undef FEEDER_STOP_PULSE_OPEN
#define FEEDER_LIFT_A_PULSE_HOME (1100U)
#define FEEDER_LIFT_A_PULSE_DOWN (1900U)
#define FEEDER_LIFT_B_PULSE_HOME (1200U)
#define FEEDER_LIFT_B_PULSE_DOWN (1800U)
#define FEEDER_STOP_PULSE_LOCK   (1300U)
#define FEEDER_STOP_PULSE_OPEN   (1700U)

#endif
