/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-31 10:47:15
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-31 15:53:58
 * @FilePath: /FyPilot/applications/common/params/lib/param/mavlink_main.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/* mavlink_main.h */
#ifndef MAVLINK_MAIN_H_
#define MAVLINK_MAIN_H_

#include <stdbool.h>
#include <stdint.h>
#include <common/mavlink.h>
#include "mavlink_stream.h"

typedef struct mavlink {
    /*  */
    mavlink_channel_t channel;       
    uint8_t system_type;              /* MAV_TYPE_* */
    uint8_t system_id;                /* 1 */
    uint8_t component_id;             /* MAV_COMP_ID_AUTOPILOT1 */

    /* 调度参数 */
    float rate_mult;                  /* 对应 _rate_mult */
    unsigned main_loop_delay;         /* 主循环周期，us */

    /* 发送缓冲状态 */
    uint8_t *tx_buffer;               
    unsigned tx_buffer_size;
    unsigned tx_buffer_used;          

    mavlink_stream_t *streams;
} mavlink_t;

/* Public API */
void mavlink_init_instance(struct mavlink *mavlink, mavlink_channel_t ch,
                           uint8_t system_type, uint8_t system_id,
                           uint8_t component_id, unsigned main_loop_delay);
void mavlink_add_stream(struct mavlink *mavlink, mavlink_stream_t *stream);
void mavlink_update(struct mavlink *mavlink, hrt_abstime now);
void mavlink_send_channel(struct mavlink *mavlink);

#endif