/* host_check 桩：tf_log.c 用到的临界区 */
#ifndef __CMSIS_OS_STUB_H
#define __CMSIS_OS_STUB_H
#define taskENTER_CRITICAL()  ((void)0)
#define taskEXIT_CRITICAL()   ((void)0)
#endif
