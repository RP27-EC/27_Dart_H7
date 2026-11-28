/* host_check 桩：替代 H7 HAL 头文件，仅提供标准整型与 NULL */
#ifndef __STM32H7xx_HAL_STUB_H
#define __STM32H7xx_HAL_STUB_H
#include <stdint.h>
#include <stddef.h>
typedef struct TIM_TypeDef_s TIM_TypeDef;   /* drv_pwm.h 只用指针 */
#endif
