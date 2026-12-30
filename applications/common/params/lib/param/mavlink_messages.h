#ifndef MAVLINK_MESSAGES_H_
#define MAVLINK_MESSAGES_H_

#include <stdint.h>

#include "mavlink_stream.h"

/* Stream operations */
typedef struct mavlink_stream_ops {
	bool (*const_rate)(void);
	uint32_t (*get_size)(mavlink_stream_t *stream);
	uint32_t (*get_size_avg)(mavlink_stream_t *stream);
	bool (*send)(mavlink_stream_t *stream);
	void (*update_data)(mavlink_stream_t *stream);
	bool (*request_message)(mavlink_stream_t *stream, float value);
	void (*destroy)(mavlink_stream_t *stream);
} mavlink_stream_ops_t;

/* Stream descriptor */
typedef struct mavlink_stream_desc {
	mavlink_stream_t *(instance)(struct mavlink *mavlink);
	const char *name;
	uint16_t id;
} mavlink_stream_desc_t;

const char *get_stream_name(uint16_t msg_id);

/*
 * C does not support function overloading, so the two C++ overloads
 *   create_mavlink_stream(const char *stream_name, Mavlink *mavlink)
 *   create_mavlink_stream(uint16_t msg_id, Mavlink *mavlink)
 * become two differently named functions here.
 */
mavlink_stream_t *create_mavlink_stream_by_name(const char *stream_name, struct mavlink *mavlink);
mavlink_stream_t *create_mavlink_stream_by_id(uint16_t msg_id, struct mavlink *mavlink);


#endif /* MAVLINK_MESSAGES_H_ */
