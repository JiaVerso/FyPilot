/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-11 14:09:10
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-24 18:42:37
 * @FilePath: /FyPilot/applications/common/mavlink_telemetry.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef MAVLINK_TELEMETRY_H
#define MAVLINK_TELEMETRY_H

#include <stdint.h>

#include "mavlink_config.h"
#include "cdc_acm_rttchardev.h"
#include "../middleware/umcn/uMcn.h"
#include "../platform/mavlink_uart_interface.h"
#include "../middleware/mavlink/c_library_v2/common/mavlink.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FREQUENCY_HEARTBEAT       1
#define FREQUENCY_ATTITUDE        20
#define FREQUENCY_RC              10
#define FREQUENCY_SYS_STATUS      1
#define FREQUENCY_BATTERY_STATUS  1
#define FREQUENCY_GLOBAL_POSITION 5

typedef struct mavlink_telemetry mavlink_telemetry_t;
typedef bool (*mavlink_send_fn_t)(mavlink_telemetry_t *self);

typedef struct
{
    uint32_t msgid;
    rt_tick_t default_period;
    rt_tick_t period;
    rt_tick_t last;
    mavlink_send_fn_t send;
} mavlink_stream_t;

enum
{
    MAVLINK_STREAM_HEARTBEAT = 0,
    MAVLINK_STREAM_SYS_STATUS,
    MAVLINK_STREAM_BATTERY_STATUS,
    MAVLINK_STREAM_ATTITUDE,
    MAVLINK_STREAM_RC_CHANNELS,
    MAVLINK_STREAM_GPS_RAW_INT,
    MAVLINK_STREAM_GLOBAL_POSITION_INT,
    MAVLINK_STREAM_COUNT
};

/* uMCN topics published by the MAVLink telemetry. */
extern mcn_topic_t *mav_heartbeat_topic;
extern mcn_topic_t *mav_sys_status_topic;
extern mcn_topic_t *mav_battery_status_topic;
extern mcn_topic_t *mav_radio_status_topic;
extern mcn_topic_t *mav_local_position_ned_topic;
extern mcn_topic_t *mav_global_position_int_topic;
extern mcn_topic_t *mav_position_target_local_ned_topic;
extern mcn_topic_t *mav_position_target_global_int_topic;
extern mcn_topic_t *mav_highres_imu_topic;
extern mcn_topic_t *mav_attitude_topic;
extern mcn_topic_t *mav_manual_control_topic;
extern mcn_topic_t *mav_command_topic;

extern mcn_sub_t mavlink_attitude_sub;
extern mcn_sub_t mavlink_rc_sub;

/* Per-message topics carry their own receive timestamp. */
#define MAVLINK_TIMESTAMPED_MSG(name, type) \
    typedef struct                          \
    {                                       \
        uint64_t timestamp_us;              \
        type name;                          \
    } mav_##name##_t

MAVLINK_TIMESTAMPED_MSG(heartbeat, mavlink_heartbeat_t);
MAVLINK_TIMESTAMPED_MSG(sys_status, mavlink_sys_status_t);
MAVLINK_TIMESTAMPED_MSG(battery_status, mavlink_battery_status_t);
MAVLINK_TIMESTAMPED_MSG(radio_status, mavlink_radio_status_t);
MAVLINK_TIMESTAMPED_MSG(local_position_ned, mavlink_local_position_ned_t);
MAVLINK_TIMESTAMPED_MSG(global_position_int, mavlink_global_position_int_t);
MAVLINK_TIMESTAMPED_MSG(position_target_local_ned, mavlink_position_target_local_ned_t);
MAVLINK_TIMESTAMPED_MSG(position_target_global_int, mavlink_position_target_global_int_t);
MAVLINK_TIMESTAMPED_MSG(highres_imu, mavlink_highres_imu_t);
MAVLINK_TIMESTAMPED_MSG(attitude, mavlink_attitude_t);
MAVLINK_TIMESTAMPED_MSG(manual_control, mavlink_manual_control_t);
MAVLINK_TIMESTAMPED_MSG(command_long, mavlink_command_long_t);

#undef MAVLINK_TIMESTAMPED_MSG

rt_err_t mp_telemetry_start(void);

#ifdef __cplusplus
}
#endif

#endif /* MAVLINK_TELEMETRY_H */
