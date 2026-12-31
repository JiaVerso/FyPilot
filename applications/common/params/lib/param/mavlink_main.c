#include "mavlink_main.h"
#include "mavlink_stream.h"
#include <string.h>

void mavlink_init_instance(mavlink_t *mavlink, mavlink_channel_t ch,
                           uint8_t system_type, uint8_t system_id,
                           uint8_t component_id, unsigned main_loop_delay)
{
    memset(mavlink, 0, sizeof(*mavlink));
    mavlink->channel         = ch;
    mavlink->system_type     = system_type;
    mavlink->system_id       = system_id;
    mavlink->component_id    = component_id;
    mavlink->rate_mult       = 1.0f;
    mavlink->main_loop_delay = main_loop_delay;
}

void mavlink_add_stream(mavlink_t *mavlink, mavlink_stream_t *stream)
{
    stream->next = mavlink->streams;
    mavlink->streams   = stream;
}

void mavlink_update(mavlink_t *mavlink, uint64_t now)
{
    for (mavlink_stream_t *s = mavlink->streams; s != NULL; s = s->next) {
        mavlink_stream_update(s, now);
    }
    mavlink_send_channel(mavlink);          /* 主循环统一 flush 一次缓冲区 */
}