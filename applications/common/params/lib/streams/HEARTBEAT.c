/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-30 17:43:35
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-31 15:21:55
 * @FilePath: /FyPilot/applications/common/params/lib/streams/HEARTBEAT.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "HEARTBEAT.h"

/* vtable */
static const mavlink_stream_ops_t heartbeat_ops = {
	.const_rate = NULL,
	.get_size = NULL,
	.get_size_avg = NULL,
	.send = heartbeat_send,
	.update_data = NULL,
	.request_message = NULL,
	.destroy = heartbeat_destroy,
};

static const mavlink_stream_desc_t mavlink_stream_heartbeat_desc = {
    .instance = mavlink_stream_heartbeat_instance,
    .name = "HEARTBEAT",    
    .id = MAVLINK_MSG_ID_HEARTBEAT
};

static bool heartbeat_send(mavlink_stream_t *base)
{

}

static void heartbeat_destroy(mavlink_stream_t *base)
{
	mavlink_stream_heartbeat_t *self = (mavlink_stream_heartbeat_t *)base;
	if (self->actuator_armed_sub >= 0) orb_unsubscribe(self->actuator_armed_sub);
	if (self->vehicle_control_mode_sub >= 0) orb_unsubscribe(self->vehicle_control_mode_sub);
	if (self->vehicle_status_sub >= 0) orb_unsubscribe(self->vehicle_status_sub);
	free(self);
}

static mavlink_stream_t *mavlink_stream_heartbeat_instance(struct mavlink *mavlink)
{
	mavlink_stream_heartbeat_t *self = (mavlink_stream_heartbeat_t *)calloc(1, sizeof(*self));
	if (self == NULL) {
		return NULL;
	}

	mavlink_stream_init(&self->base, &heartbeat_ops, &mavlink_stream_heartbeat_desc, mavlink);
	return &self->base;
}