#include "mavlink_messages.h"
#include "mavlink_stream.h"

/* init all mavlink streams */
static void mavlink_stream_init(const mavlink_stream_desc_t *desc, const mavlink_stream_ops_t *ops, struct mavlink *mavlink)
{
    /* 构造函数 */
    if (desc == NULL || ops == NULL || mavlink == NULL)
        return NULL;

    mavlink_stream_t *stream = (mavlink_stream_t *)malloc(sizeof(mavlink_stream_t));
    if (stream == NULL)
        return NULL;

    stream->ops = ops;
    stream->desc = desc;
    stream->mavlink = mavlink;
    stream->interval = 1000000;          // 1HZ
    stream->last_sent = hrt_absolute_time();
    stream->first_message_sent = false;
    stream->default_update_data = false;
    stream->next = NULL;

    return stream;
}

/* set interval */
static void mavlink_stream_set_interval(mavlink_stream_t *stream, int own_interval)
{
    /*  */
    if (stream == NULL)
        return NULL;
    
    stream->interval = own_interval; 
    return stream;
}

/* read interval */
static int  mavlink_stream_get_interval(mavlink_stream_t *stream)
{
    /*  */
    return stream->interval;
}


/* -----------------Raw pointer read encapsulation------------------ */

/* read mavlink stream name */
static const char *mavlink_stream_get_name(mavlink_stream_t *stream)
{
    /*  */
    return stream->desc->name;
}

/* read mavlink stream msg id */
static uint16_t mavlink_stream_get_id(mavlink_stream_t *stream)
{
   /*  */
   return stream->desc->id;
}

/* read mavlink stream size */
static unsigned mavlink_stream_get_size(mavlink_stream_t *stream)
{
    /*  */
    return stream->desc->size;
}


static void mavlink_stream_reset_last_sent(mavlink_stream_t *stream)
{
    /*  */
    return stream->last_sent;
}

static bool mavlink_stream_request_message(mavlink_stream_t *stream)
{
    /*  */
    return stream->ops->request_message();
}

void mavlink_stream_destroy(mavlink_stream_t *stream)
{
    /*  */
    free(stream);
}

int mavlink_stream_update(mavlink_stream_t *stream)
{
    // if (stream->ops->send(stream)) {
    //     stream->last_sent = ((interval > 0) && ((int64_t)(1.5f * interval) > dt))
    //             ? stream->last_sent + (hrt_abstime)interval
    //             : t;

    // if (!stream->first_message_sent) stream->first_message_sent = true;
    // return 0;
	// } else {
	// 	return -1;
	// }
}