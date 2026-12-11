/* host_check 桩：tf_log.c 用到的系统毫秒 */
#ifndef __MAIN_STUB_H
#define __MAIN_STUB_H
#include <stdint.h>
static inline uint32_t HAL_GetTick(void) { return 0U; }
#endif
