/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-11-23 15:30:16
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-01 11:51:10
 * @FilePath: /FyPilot/applications/core/pid/control_task.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include <rtthread.h>
#include <stdbool.h>

#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CONTROL_THREAD_STACK_SIZE 8192

typedef struct rate_param_s
{
    float rcCommandf;                   /* 带符号摇杆量，[-1, 1] */
    float centerSensitivity;            /* 目标角速度变化率 */ 
    float maxRate;                      /* 最大角速度 */ 

} rate_param_t;

rt_err_t mp_control_start(void);

#ifdef __cplusplus
}
#endif

#endif
