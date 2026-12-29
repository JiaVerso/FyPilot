/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-24 09:38:32
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-29 19:54:21
 * @FilePath: /FyPilot/applications/common/mavlink_telemetry.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include <rtthread.h>
#include <stdbool.h>
#include <stdint.h>

#include "mavlink_telemetry.h"
#include "mavlink_uart_interface.h"
#include "../middleware/umcn/uMcn_topic.h"
#include "../platform/mp_time.h"

/* Implemented in mavlink_uart_interface.c for the usb-acm0 character device. */
extern int mavlink_cdc_start(mavlink_uart_t *port);

#define MAVLINK_MS_TO_TICKS(ms) \
    ((rt_tick_t)((((uint32_t)(ms)) * (uint32_t)RT_TICK_PER_SECOND + 999U) / 1000U))
#define MAVLINK_ENCODE_VERSION(major, minor, patch, type)                  \
    ((((uint32_t)(major) & 0xFFU) << 24) |                                \
     (((uint32_t)(minor) & 0xFFU) << 16) |                                \
     (((uint32_t)(patch) & 0xFFU) << 8) |                                 \
     ((uint32_t)(type) & 0xFFU))

#define MAVLINK_POLL_INTERVAL_MS          1U
#define MAVLINK_RX_MESSAGES_PER_POLL      32U
#define MAVLINK_MIN_STREAM_INTERVAL_US    10000U     /* Upper bound: 100 Hz. */
#define MAVLINK_MAX_STREAM_INTERVAL_US    60000000U  /* Lower bound: 60 s.   */
#define MAVLINK_MAVLINK2_MAX_MSGID        16777215U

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

static bool mavlink_send_heartbeat(mavlink_telemetry_t *self);
static bool mavlink_send_sys_status(mavlink_telemetry_t *self);
static bool mavlink_send_battery_status(mavlink_telemetry_t *self);
static bool mavlink_send_attitude(mavlink_telemetry_t *self);
static bool mavlink_send_rc_channels(mavlink_telemetry_t *self);
static bool mavlink_send_gps_raw_int(mavlink_telemetry_t *self);
static bool mavlink_send_global_position_int(mavlink_telemetry_t *self);
static bool mavlink_send_autopilot_version(mavlink_telemetry_t *self);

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

static const mavlink_stream_t mavlink_stream_defaults[MAVLINK_STREAM_COUNT] =
{
    [MAVLINK_STREAM_HEARTBEAT] =
    {
        MAVLINK_MSG_ID_HEARTBEAT,
        MAVLINK_MS_TO_TICKS(MAVLINK_HEARTBEAT_PERIOD_MS),
        0U, 0U,
        mavlink_send_heartbeat
    },
    [MAVLINK_STREAM_SYS_STATUS] =
    {
        MAVLINK_MSG_ID_SYS_STATUS,
        MAVLINK_MS_TO_TICKS(MAVLINK_SYS_STATUS_PERIOD_MS),
        0U, 0U,
        mavlink_send_sys_status
    },
    [MAVLINK_STREAM_BATTERY_STATUS] =
    {
        MAVLINK_MSG_ID_BATTERY_STATUS,
        MAVLINK_MS_TO_TICKS(MAVLINK_BATTERY_STATUS_PERIOD_MS),
        0U, 0U,
        mavlink_send_battery_status
    },
    [MAVLINK_STREAM_ATTITUDE] =
    {
        MAVLINK_MSG_ID_ATTITUDE,
        MAVLINK_MS_TO_TICKS(MAVLINK_ATTITUDE_PERIOD_MS),
        0U, 0U,
        mavlink_send_attitude
    },
    [MAVLINK_STREAM_RC_CHANNELS] =
    {
        MAVLINK_MSG_ID_RC_CHANNELS,
        MAVLINK_MS_TO_TICKS(MAVLINK_RC_CHANNELS_PERIOD_MS),
        0U, 0U,
        mavlink_send_rc_channels
    },
    [MAVLINK_STREAM_GPS_RAW_INT] =
    {
        MAVLINK_MSG_ID_GPS_RAW_INT,
        MAVLINK_MS_TO_TICKS(MAVLINK_GPS_RAW_INT_PERIOD_MS),
        0U, 0U,
        mavlink_send_gps_raw_int
    },
    [MAVLINK_STREAM_GLOBAL_POSITION_INT] =
    {
        MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
        MAVLINK_MS_TO_TICKS(MAVLINK_GLOBAL_POSITION_INT_PERIOD_MS),
        0U, 0U,
        mavlink_send_global_position_int
    },
};

/**
 * @brief Runtime context of the MAVLink telemetry service.
 *
 * The service owns the transport, uMCN subscribers, stream scheduler and
 * protocol identity. All state is kept on the static instance so the
 * telemetry thread never needs dynamic allocation.
 */
struct mavlink_telemetry
{
    bool started;
    mavlink_uart_t port;
    struct rt_thread thread;
    uint8_t stack[4096] __attribute__((aligned(8)));

    mcn_sub_t attitude_sub;
    mcn_sub_t rc_sub;

    uint8_t system_id;
    uint8_t component_id;
    uint8_t system_type;
    uint8_t autopilot_type;

    mavlink_stream_t streams[MAVLINK_STREAM_COUNT];
    bool version_pending;
};

static mavlink_telemetry_t mavlink_telemetry;

static uint32_t mavlink_now_ms(void)
{
    return mp_time_now_ms();
}

static bool mavlink_read_attitude(mavlink_telemetry_t *self, attitude_msg_t *out)
{
    if (self->attitude_sub == RT_NULL || out == RT_NULL)
        return false;

    if (mcn_copy(self->attitude_sub, out, RT_FALSE) != MCN_OK)
        return false;

    return out->valid;
}

static bool mavlink_read_rc(mavlink_telemetry_t *self, rc_channels_msg_t *out)
{
    if (self->rc_sub == RT_NULL || out == RT_NULL)
        return false;

    if (mcn_copy(self->rc_sub, out, RT_FALSE) != MCN_OK)
        return false;

    return out->valid;
}

static bool mavlink_send_message(mavlink_telemetry_t *self,
                                 const mavlink_message_t *message)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    uint16_t length;

    if (!mavlink_uart_is_open(&self->port))
        return false;

    length = mavlink_msg_to_send_buffer(buffer, message);
    if (length == 0U)
        return false;

    /* mavlink_uart_write_bytes() serializes writes via port->tx_lock. */
    return mavlink_uart_write_bytes(&self->port, buffer, length) == 0;
}

static bool mavlink_send_command_ack(mavlink_telemetry_t *self,
                                     uint8_t target_system,
                                     uint8_t target_component,
                                     uint16_t command,
                                     uint8_t result,
                                     int32_t result_param2)
{
    mavlink_message_t message;

    mavlink_msg_command_ack_pack(self->system_id, self->component_id,
                                 &message, command, result, 0U,
                                 result_param2, target_system,
                                 target_component);
    return mavlink_send_message(self, &message);
}

static bool mavlink_send_heartbeat(mavlink_telemetry_t *self)
{
    mavlink_message_t message;
    mavlink_heartbeat_t packet = {0};

    packet.type = self->system_type;
    packet.autopilot = self->autopilot_type;
    packet.base_mode = MAV_MODE_FLAG_STABILIZE_ENABLED |
                       MAV_MODE_FLAG_MANUAL_INPUT_ENABLED;
    packet.custom_mode = 0U;
    packet.system_status = MAV_STATE_STANDBY;
    packet.mavlink_version = 3U;

    mavlink_msg_heartbeat_encode(self->system_id, self->component_id,
                                 &message, &packet);
    return mavlink_send_message(self, &message);
}

static bool mavlink_send_sys_status(mavlink_telemetry_t *self)
{
    mavlink_message_t message;
    mavlink_sys_status_t packet = {0};
    attitude_msg_t attitude;
    rc_channels_msg_t rc;
    bool attitude_valid = mavlink_read_attitude(self, &attitude);
    bool rc_valid = mavlink_read_rc(self, &rc);
    uint32_t present = 0U;
    uint32_t enabled = 0U;
    uint32_t health = 0U;

    (void)attitude;
    (void)rc;

#if defined(BSP_USING_BMI270)
    present |= (uint32_t)(MAV_SYS_STATUS_SENSOR_3D_GYRO |
                          MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                          MAV_SYS_STATUS_AHRS);
    enabled |= (uint32_t)(MAV_SYS_STATUS_SENSOR_3D_GYRO |
                          MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                          MAV_SYS_STATUS_AHRS);
    if (attitude_valid)
    {
        health |= (uint32_t)(MAV_SYS_STATUS_SENSOR_3D_GYRO |
                             MAV_SYS_STATUS_SENSOR_3D_ACCEL |
                             MAV_SYS_STATUS_AHRS);
    }
#endif

#if defined(BSP_USING_CRSF)
    present |= (uint32_t)MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
    enabled |= (uint32_t)MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
    if (rc_valid)
        health |= (uint32_t)MAV_SYS_STATUS_SENSOR_RC_RECEIVER;
#endif

    packet.onboard_control_sensors_present = present;
    packet.onboard_control_sensors_enabled = enabled;
    packet.onboard_control_sensors_health = health;
    packet.load = 0U;
    packet.voltage_battery = UINT16_MAX;
    packet.current_battery = -1;
    packet.battery_remaining = -1;
    packet.drop_rate_comm = 0U;
    packet.errors_comm = 0U;
    packet.errors_count1 = 0U;
    packet.errors_count2 = 0U;
    packet.errors_count3 = 0U;
    packet.errors_count4 = 0U;
    packet.onboard_control_sensors_present_extended = 0U;
    packet.onboard_control_sensors_enabled_extended = 0U;
    packet.onboard_control_sensors_health_extended = 0U;

    mavlink_msg_sys_status_encode(self->system_id, self->component_id,
                                  &message, &packet);
    return mavlink_send_message(self, &message);
}

static bool mavlink_send_battery_status(mavlink_telemetry_t *self)
{
    mavlink_message_t message;
    mavlink_battery_status_t packet = {0};

    packet.id = 0U;
    packet.battery_function = MAV_BATTERY_FUNCTION_UNKNOWN;
    packet.type = MAV_BATTERY_TYPE_UNKNOWN;
    packet.temperature = INT16_MAX;
    for (uint32_t i = 0U; i < 10U; ++i)
        packet.voltages[i] = UINT16_MAX;
    packet.current_battery = -1;
    packet.current_consumed = -1;
    packet.energy_consumed = -1;
    packet.battery_remaining = -1;
    packet.time_remaining = 0;
    packet.charge_state = MAV_BATTERY_CHARGE_STATE_UNDEFINED;
    for (uint32_t i = 0U; i < 4U; ++i)
        packet.voltages_ext[i] = 0U;
    packet.mode = 0U;
    packet.fault_bitmask = 0U;

    mavlink_msg_battery_status_encode(self->system_id, self->component_id,
                                      &message, &packet);
    return mavlink_send_message(self, &message);
}

static bool mavlink_send_attitude(mavlink_telemetry_t *self)
{
    attitude_msg_t source;
    mavlink_message_t message;
    mavlink_attitude_t packet = {0};

    if (!mavlink_read_attitude(self, &source))
        return false;

    packet.time_boot_ms = mavlink_now_ms();
    packet.roll = source.angle_rad[0];
    packet.pitch = source.angle_rad[1];
    packet.yaw = source.angle_rad[2];
    packet.rollspeed = source.gyro_rad_s[0];
    packet.pitchspeed = source.gyro_rad_s[1];
    packet.yawspeed = source.gyro_rad_s[2];

    mavlink_msg_attitude_encode(self->system_id, self->component_id,
                                &message, &packet);
    return mavlink_send_message(self, &message);
}

static uint16_t mavlink_crsf_raw_to_us(uint16_t raw)
{
    const uint32_t crsf_min = 172U;
    const uint32_t crsf_max = 1811U;

    if (raw <= crsf_min)
        return 1000U;
    if (raw >= crsf_max)
        return 2000U;

    return (uint16_t)(1000U +
        ((((uint32_t)raw - crsf_min) * 1000U +
          (crsf_max - crsf_min) / 2U) / (crsf_max - crsf_min)));
}

static bool mavlink_send_rc_channels(mavlink_telemetry_t *self)
{
    rc_channels_msg_t source;
    mavlink_message_t message;
    mavlink_rc_channels_t packet = {0};

    if (!mavlink_read_rc(self, &source))
        return false;

    packet.time_boot_ms = mavlink_now_ms();
    packet.chancount = 16U;
    packet.chan1_raw = mavlink_crsf_raw_to_us(source.raw[0]);
    packet.chan2_raw = mavlink_crsf_raw_to_us(source.raw[1]);
    packet.chan3_raw = mavlink_crsf_raw_to_us(source.raw[2]);
    packet.chan4_raw = mavlink_crsf_raw_to_us(source.raw[3]);
    packet.chan5_raw = mavlink_crsf_raw_to_us(source.raw[4]);
    packet.chan6_raw = mavlink_crsf_raw_to_us(source.raw[5]);
    packet.chan7_raw = mavlink_crsf_raw_to_us(source.raw[6]);
    packet.chan8_raw = mavlink_crsf_raw_to_us(source.raw[7]);
    packet.chan9_raw = mavlink_crsf_raw_to_us(source.raw[8]);
    packet.chan10_raw = mavlink_crsf_raw_to_us(source.raw[9]);
    packet.chan11_raw = mavlink_crsf_raw_to_us(source.raw[10]);
    packet.chan12_raw = mavlink_crsf_raw_to_us(source.raw[11]);
    packet.chan13_raw = mavlink_crsf_raw_to_us(source.raw[12]);
    packet.chan14_raw = mavlink_crsf_raw_to_us(source.raw[13]);
    packet.chan15_raw = mavlink_crsf_raw_to_us(source.raw[14]);
    packet.chan16_raw = mavlink_crsf_raw_to_us(source.raw[15]);
    packet.chan17_raw = 0U;
    packet.chan18_raw = 0U;
    packet.rssi = UINT8_MAX;

    mavlink_msg_rc_channels_encode(self->system_id, self->component_id,
                                   &message, &packet);
    return mavlink_send_message(self, &message);
}

static bool mavlink_send_global_position_int(mavlink_telemetry_t *self)
{
    (void)self;

    /*
     * No GPS/position uMCN topic or estimator output exists yet. Do not emit a
     * fabricated fix; hook a real position source here when one is available.
     */
    return false;
}

static bool mavlink_send_gps_raw_int(mavlink_telemetry_t *self)
{
    (void)self;

    /* Same policy as GLOBAL_POSITION_INT: send only with real GPS data. */
    return false;
}

static bool mavlink_send_autopilot_version(mavlink_telemetry_t *self)
{
    mavlink_message_t message;
    mavlink_autopilot_version_t packet = {0};

    packet.capabilities = (uint64_t)MAV_PROTOCOL_CAPABILITY_MAVLINK2;
    packet.flight_sw_version = MAVLINK_ENCODE_VERSION(
        FYPILOT_FW_VERSION_MAJOR,
        FYPILOT_FW_VERSION_MINOR,
        FYPILOT_FW_VERSION_PATCH,
        FYPILOT_FW_VERSION_TYPE);
    packet.middleware_sw_version = 0U;
    packet.os_sw_version = MAVLINK_ENCODE_VERSION(
        RT_VERSION_MAJOR,
        RT_VERSION_MINOR,
        RT_VERSION_PATCH,
        FIRMWARE_VERSION_TYPE_OFFICIAL);
    packet.board_version =
        ((uint32_t)FYPILOT_BOARD_TYPE << 16) |
        (((uint32_t)FYPILOT_BOARD_REVISION & 0xFFU) << 8) |
        ((uint32_t)FYPILOT_BOARD_SILICON_ID & 0xFFU);
    packet.vendor_id = FYPILOT_VENDOR_ID;
    packet.product_id = FYPILOT_PRODUCT_ID;
    packet.uid = 0U;

    mavlink_msg_autopilot_version_encode(self->system_id,
                                         self->component_id,
                                         &message, &packet);
    return mavlink_send_message(self, &message);
}

static mavlink_stream_t *mavlink_find_stream(mavlink_telemetry_t *self,
                                             uint32_t msgid)
{
    for (uint32_t i = 0U; i < MAVLINK_STREAM_COUNT; ++i)
    {
        if (self->streams[i].msgid == msgid)
            return &self->streams[i];
    }

    return RT_NULL;
}

static bool mavlink_stream_has_data(mavlink_telemetry_t *self,
                                    const mavlink_stream_t *stream)
{
    attitude_msg_t attitude;
    rc_channels_msg_t rc;

    switch (stream->msgid)
    {
        case MAVLINK_MSG_ID_HEARTBEAT:
        case MAVLINK_MSG_ID_SYS_STATUS:
        case MAVLINK_MSG_ID_BATTERY_STATUS:
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION:
            return true;

        case MAVLINK_MSG_ID_ATTITUDE:
            return mavlink_read_attitude(self, &attitude);

        case MAVLINK_MSG_ID_RC_CHANNELS:
            return mavlink_read_rc(self, &rc);

        default:
            return false;
    }
}

static uint8_t mavlink_apply_message_interval(mavlink_stream_t *stream,
                                              float interval_us)
{
    rt_tick_t period;

    if (interval_us == -1.0f)
    {
        period = 0U;
    }
    else if (interval_us == 0.0f)
    {
        period = stream->default_period;
    }
    else if (interval_us > 0.0f)
    {
        if (interval_us < (float)MAVLINK_MIN_STREAM_INTERVAL_US)
            interval_us = (float)MAVLINK_MIN_STREAM_INTERVAL_US;
        if (interval_us > (float)MAVLINK_MAX_STREAM_INTERVAL_US)
            interval_us = (float)MAVLINK_MAX_STREAM_INTERVAL_US;

        period = (rt_tick_t)(interval_us * (float)RT_TICK_PER_SECOND /
                             1000000.0f + 0.5f);
        if (period == 0U)
            period = 1U;
    }
    else
    {
        return MAV_RESULT_DENIED;
    }

    stream->period = period;
    stream->last = rt_tick_get() - period;
    return MAV_RESULT_ACCEPTED;
}

static void mavlink_process_command_long(mavlink_telemetry_t *self,
                                         const mavlink_message_t *msg,
                                         const mavlink_command_long_t *command)
{
    uint8_t result = MAV_RESULT_UNSUPPORTED;
    mavlink_stream_t *requested_stream = RT_NULL;
    bool send_version = false;

    if (command->target_system != 0U &&
        command->target_system != self->system_id)
        return;
    if (command->target_component != 0U &&
        command->target_component != self->component_id)
        return;

    switch (command->command)
    {
        case MAV_CMD_SET_MESSAGE_INTERVAL:
        {
            if (!(command->param1 >= 0.0f) ||
                command->param1 > (float)MAVLINK_MAVLINK2_MAX_MSGID ||
                command->param1 != (float)(uint32_t)command->param1)
            {
                result = MAV_RESULT_DENIED;
                break;
            }

            mavlink_stream_t *stream = mavlink_find_stream(
                self, (uint32_t)command->param1);
            if (stream == RT_NULL)
            {
                result = MAV_RESULT_UNSUPPORTED;
                break;
            }

            result = mavlink_apply_message_interval(stream, command->param2);
            break;
        }

        case MAV_CMD_REQUEST_MESSAGE:
        {
            if (!(command->param1 >= 0.0f) ||
                command->param1 > (float)MAVLINK_MAVLINK2_MAX_MSGID ||
                command->param1 != (float)(uint32_t)command->param1)
            {
                result = MAV_RESULT_DENIED;
                break;
            }

            uint32_t msgid = (uint32_t)command->param1;
            if (msgid == MAVLINK_MSG_ID_AUTOPILOT_VERSION)
            {
                result = MAV_RESULT_ACCEPTED;
                send_version = true;
                break;
            }

            mavlink_stream_t *stream = mavlink_find_stream(self, msgid);
            if (stream == RT_NULL)
            {
                result = MAV_RESULT_UNSUPPORTED;
                break;
            }
            if (!mavlink_stream_has_data(self, stream))
            {
                result = MAV_RESULT_TEMPORARILY_REJECTED;
                break;
            }

            result = MAV_RESULT_ACCEPTED;
            requested_stream = stream;
            break;
        }

        case MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
        {
            if (command->param1 != 0.0f && command->param1 != 1.0f)
            {
                result = MAV_RESULT_DENIED;
                break;
            }

            result = MAV_RESULT_ACCEPTED;
            send_version = (command->param1 == 1.0f);
            break;
        }

        default:
            result = MAV_RESULT_UNSUPPORTED;
            break;
    }

    mavlink_send_command_ack(self, msg->sysid, msg->compid,
                             command->command, result, 0);

    if (result == MAV_RESULT_ACCEPTED)
    {
        if (send_version)
            (void)mavlink_send_autopilot_version(self);
        else if (requested_stream != RT_NULL)
            (void)requested_stream->send(self);
    }
}

/* Heartbeat */
static void mavlink_handle_heartbeat(const mavlink_message_t *msg)
{
    mav_heartbeat_t packet;

    mavlink_msg_heartbeat_decode(msg, &packet.heartbeat);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_heartbeat_topic, &packet);
}

/* SYS Status */
static void mavlink_handle_sys_status(const mavlink_message_t *msg)
{
    mav_sys_status_t packet;

    mavlink_msg_sys_status_decode(msg, &packet.sys_status);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_sys_status_topic, &packet);
}

/* Battery Status */
static void mavlink_handle_battery_status(const mavlink_message_t *msg)
{
    mav_battery_status_t packet;

    mavlink_msg_battery_status_decode(msg, &packet.battery_status);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_battery_status_topic, &packet);
}

/* Radio Status */
static void mavlink_handle_radio_status(const mavlink_message_t *msg)
{
    mav_radio_status_t packet;

    mavlink_msg_radio_status_decode(msg, &packet.radio_status);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_radio_status_topic, &packet);
}

/* Local Position NED */
static void mavlink_handle_local_position_ned(const mavlink_message_t *msg)
{
    mav_local_position_ned_t packet;

    mavlink_msg_local_position_ned_decode(msg, &packet.local_position_ned);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_local_position_ned_topic, &packet);
}

/* Global Position INT */
static void mavlink_handle_global_position_int(const mavlink_message_t *msg)
{
    mav_global_position_int_t packet;

    mavlink_msg_global_position_int_decode(msg, &packet.global_position_int);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_global_position_int_topic, &packet);
}

/* Position Target Local NED */
static void mavlink_handle_position_target_local_ned(const mavlink_message_t *msg)
{
    mav_position_target_local_ned_t packet;

    mavlink_msg_position_target_local_ned_decode(msg, &packet.position_target_local_ned);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_position_target_local_ned_topic, &packet);
}

/* Position Target Global INT */
static void mavlink_handle_position_target_global_int(const mavlink_message_t *msg)
{
    mav_position_target_global_int_t packet;

    mavlink_msg_position_target_global_int_decode(msg, &packet.position_target_global_int);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_position_target_global_int_topic, &packet);
}

/* High Resolution IMU */
static void mavlink_handle_highres_imu(const mavlink_message_t *msg)
{
    mav_highres_imu_t packet;

    mavlink_msg_highres_imu_decode(msg, &packet.highres_imu);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_highres_imu_topic, &packet);
}

/* Attitude */
static void mavlink_handle_attitude(const mavlink_message_t *msg)
{
    mav_attitude_t packet;

    mavlink_msg_attitude_decode(msg, &packet.attitude);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_attitude_topic, &packet);
}

/* Manual Control */
static void mavlink_handle_manual_control(const mavlink_message_t *msg)
{
    mav_manual_control_t packet;

    mavlink_msg_manual_control_decode(msg, &packet.manual_control);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_manual_control_topic, &packet);
}

/* Command Long */
static void mavlink_handle_command_long(mavlink_telemetry_t *self,
                                        const mavlink_message_t *msg)
{
    mav_command_long_t packet;

    mavlink_msg_command_long_decode(msg, &packet.command_long);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_command_topic, &packet);
    mavlink_process_command_long(self, msg, &packet.command_long);
}

/**
 * @brief Dispatch a decoded MAVLink message to its handler.
 *
 * @param self is the telemetry service context.
 * @param msg is the pointer to the decoded MAVLink message.
 *
 * @note This function runs in the telemetry thread context.
 */
static void mavlink_dispatch(mavlink_telemetry_t *self,
                             const mavlink_message_t *msg)
{
    switch (msg->msgid)
    {
        case MAVLINK_MSG_ID_HEARTBEAT:
            mavlink_handle_heartbeat(msg);
            break;

        case MAVLINK_MSG_ID_SYS_STATUS:
            mavlink_handle_sys_status(msg);
            break;

        case MAVLINK_MSG_ID_BATTERY_STATUS:
            mavlink_handle_battery_status(msg);
            break;

        case MAVLINK_MSG_ID_RADIO_STATUS:
            mavlink_handle_radio_status(msg);
            break;

        case MAVLINK_MSG_ID_LOCAL_POSITION_NED:
            mavlink_handle_local_position_ned(msg);
            break;

        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            mavlink_handle_global_position_int(msg);
            break;

        case MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED:
            mavlink_handle_position_target_local_ned(msg);
            break;

        case MAVLINK_MSG_ID_POSITION_TARGET_GLOBAL_INT:
            mavlink_handle_position_target_global_int(msg);
            break;

        case MAVLINK_MSG_ID_HIGHRES_IMU:
            mavlink_handle_highres_imu(msg);
            break;

        case MAVLINK_MSG_ID_ATTITUDE:
            mavlink_handle_attitude(msg);
            break;

        case MAVLINK_MSG_ID_MANUAL_CONTROL:
            mavlink_handle_manual_control(msg);
            break;

        case MAVLINK_MSG_ID_COMMAND_LONG:
            mavlink_handle_command_long(self, msg);
            break;

        default:
            break;
    }
}

static void mavlink_process_rx(mavlink_telemetry_t *self)
{
    mavlink_message_t message;

    for (uint32_t i = 0U; i < MAVLINK_RX_MESSAGES_PER_POLL; ++i)
    {
        int result = mavlink_uart_read_message(&self->port, &message, 0);
        if (result != 1)
            break;

        mavlink_dispatch(self, &message);
    }
}

static void mavlink_init_streams(mavlink_telemetry_t *self, rt_tick_t now)
{
    for (uint32_t i = 0U; i < MAVLINK_STREAM_COUNT; ++i)
    {
        self->streams[i].msgid = mavlink_stream_defaults[i].msgid;
        self->streams[i].default_period =
            mavlink_stream_defaults[i].default_period;
        self->streams[i].period =
            mavlink_stream_defaults[i].default_period;
        self->streams[i].send = mavlink_stream_defaults[i].send;
        self->streams[i].last = now - self->streams[i].period;
    }
}

static bool mavlink_open_port(mavlink_telemetry_t *self)
{
    if (mavlink_uart_is_open(&self->port))
        return true;

    if (rt_device_find(self->port.name) == RT_NULL)
        return false;

    return mavlink_cdc_start(&self->port) == 0;
}

static void mavlink_thread_entry(void *parameter)
{
    mavlink_telemetry_t *self = (mavlink_telemetry_t *)parameter;

    /* usb-acm0 only becomes ready after USB enumeration/configuration. */
    while (!mavlink_open_port(self))
        rt_thread_mdelay(100U);

    mavlink_init_streams(self, rt_tick_get());

    while (1)
    {
        mavlink_process_rx(self);

        rt_tick_t now = rt_tick_get();

        for (uint32_t i = 0U; i < MAVLINK_STREAM_COUNT; ++i)
        {
            mavlink_stream_t *stream = &self->streams[i];

            if (stream->period == 0U)
                continue;

            if ((rt_tick_t)(now - stream->last) < stream->period)
                continue;

            (void)stream->send(self);
            stream->last = now;
        }

        if (self->version_pending)
            self->version_pending = !mavlink_send_autopilot_version(self);

        rt_thread_mdelay(MAVLINK_POLL_INTERVAL_MS);
    }
}

rt_err_t mp_telemetry_start(void)
{
    mavlink_telemetry_t *self = &mavlink_telemetry;
    rt_err_t err;

    if (self->started)
        return -RT_EBUSY;

    rt_memset(self, 0, sizeof(*self));
    self->system_id = MAVLINK_SYSTEM_ID;
    self->component_id = MAVLINK_COMPONENT_ID;
    self->system_type = MAV_TYPE_QUADROTOR;
    self->autopilot_type = MAV_AUTOPILOT_GENERIC;
    self->version_pending = true;

    /* Bind to the topics advertised by uMcn_topics_init(). */
    self->attitude_sub = mavlink_attitude_sub;
    if (self->attitude_sub == RT_NULL)
        self->attitude_sub = mcn_subscribe("attitude", RT_TRUE);
    mavlink_attitude_sub = self->attitude_sub;

    self->rc_sub = mavlink_rc_sub;
    if (self->rc_sub == RT_NULL)
        self->rc_sub = mcn_subscribe("rc_channels", RT_TRUE);
    mavlink_rc_sub = self->rc_sub;

    if (self->attitude_sub == RT_NULL || self->rc_sub == RT_NULL)
        rt_kprintf("[mavlink] warning: telemetry subscriptions incomplete\n");

    /* Initialize USB CDC, register descriptors and usb-acm0. */
    cdc_acm_chardev_init(0, USB_OTG_FS_PERIPH_BASE);
    if (mavlink_CDC_init(&self->port, "usb-acm0") != 0)
        return -RT_ERROR;
    self->port.chan = MAVLINK_COMM_1;

    err = rt_thread_init(&self->thread, "mavlink",
                         mavlink_thread_entry, self,
                         self->stack, sizeof(self->stack),
                         12, 10);
    if (err != RT_EOK)
    {
        mavlink_uart_deinit(&self->port);
        return err;
    }

    err = rt_thread_startup(&self->thread);
    if (err != RT_EOK)
    {
        rt_thread_detach(&self->thread);
        mavlink_uart_deinit(&self->port);
        return err;
    }

    self->started = true;
    return RT_EOK;
}
