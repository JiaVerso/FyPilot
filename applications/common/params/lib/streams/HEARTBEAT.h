/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-30 17:42:47
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-31 15:19:48
 * @FilePath: /FyPilot/applications/common/params/lib/streams/HEARTBEAT.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef HEARTBEAT_H
#define HEARTBEAT_H

#include "mavlink_main.h"
#include "mavlink_messages.h"
#include "mavlink_stream.h"

#ifdef __cplusplus
extern "C" {
#endif

extern const mavlink_stream_desc_t mavlink_stream_heartbeat_desc;

/* 存放heartbeat具体的流数据 */
typedef struct mavlink_stream_heartbeat
{
    /* 基类结构体作为第一个成员 */
    mavlink_stream_t base;

    /* 私有topic订阅 */
    int actuator_armed_sub;
    int vehicle_control_mode_sub;
    int vehicle_status_sub;
} mavlink_stream_heartbeat_t;

#ifdef __cplusplus
}
#endif

#endif /* HEARTBEAT_HPP */