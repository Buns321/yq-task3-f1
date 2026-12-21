#ifndef JUSTFLOAT_FORMATTER_H
#define JUSTFLOAT_FORMATTER_H

#include "formatter_base.h"
#include <stdint.h>

#ifndef JUSTFLOAT_MAX_CH
#define JUSTFLOAT_MAX_CH    16u
#endif

#define JUSTFLOAT_TAIL_LEN  4u
#define JUSTFLOAT_BUF_SIZE  (JUSTFLOAT_MAX_CH * sizeof(float) + JUSTFLOAT_TAIL_LEN)

/* 无状态格式化器单例，可挂载到任意 comm 设备 */
const formatter_base_t *JustFloat_Formatter_Get(void);

#endif // JUSTFLOAT_FORMATTER_H
