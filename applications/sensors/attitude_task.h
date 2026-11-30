/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-11-16 15:23:56
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-11-16 15:42:20
 * @FilePath: /FyPilot/applications/sensors/attitude_task.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef MP_TASK_ATTITUDE_H
#define MP_TASK_ATTITUDE_H

#include <rtthread.h>

#define DEG_TO_RAD 0.017453292519943295f

rt_err_t mp_attitude_start(void);

#endif