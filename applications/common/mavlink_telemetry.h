/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-11 14:09:10
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-29 18:00:00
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

/* MAVLink system identity. Keep all telemetry messages on the same pair. */
#define MAVLINK_SYSTEM_ID                 1U
#define MAVLINK_COMPONENT_ID              1U

/* FyPilot firmware/board identity reported in AUTOPILOT_VERSION. */
#define FYPILOT_FW_VERSION_MAJOR          0U
#define FYPILOT_FW_VERSION_MINOR          1U
#define FYPILOT_FW_VERSION_PATCH          0U
#define FYPILOT_FW_VERSION_TYPE           FIRMWARE_VERSION_TYPE_DEV

#define FYPILOT_BOARD_TYPE                0U      /* No MAV board type assigned yet. */
#define FYPILOT_BOARD_REVISION            1U
#define FYPILOT_BOARD_SILICON_ID          0U
#define FYPILOT_VENDOR_ID                 0x1209U
#define FYPILOT_PRODUCT_ID                0x5740U

/* Default telemetry stream periods. */
#define MAVLINK_HEARTBEAT_PERIOD_MS       1000U
#define MAVLINK_SYS_STATUS_PERIOD_MS      1000U
#define MAVLINK_BATTERY_STATUS_PERIOD_MS  1000U
#define MAVLINK_ATTITUDE_PERIOD_MS        50U
#define MAVLINK_RC_CHANNELS_PERIOD_MS     100U
#define MAVLINK_GPS_RAW_INT_PERIOD_MS     200U
#define MAVLINK_GLOBAL_POSITION_INT_PERIOD_MS 200U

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
