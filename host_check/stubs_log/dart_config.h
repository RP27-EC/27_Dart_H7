/* host_check 覆盖层：关闭 RP_Log 后端，只检查事件环与文字 */
#include "../../Application/ConfigLayer/dart_config.h"
#undef DART_TF_LOG_ENABLE
#define DART_TF_LOG_ENABLE (0)
