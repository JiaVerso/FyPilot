/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-31 10:11:43
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-31 14:50:19
 * @FilePath: /FyPilot/applications/common/params/lib/param/mavlink_stream.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */

#include <stdint.h>

#include "mavlink_stream.h"
#include "mavlink_main.h"
#include "mavlink_messages.h"

/* stream definition on the streams/XXX.h */
typedef struct mavlink_stream 
{
	const mavlink_stream_ops_t *ops;   /* vtable */
	const mavlink_stream_desc_t *desc; 
	struct mavlink *mavlink;          

	int interval;                  
	uint64_t last_sent;        
	bool first_message_sent;       
	bool default_update_data;      

} mavlink_stream_t;

void mavlink_stream_destroy(mavlink_stream_t *stream);
int mavlink_stream_update(mavlink_stream_t *stream);