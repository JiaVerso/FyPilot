/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-11 14:09:10
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-16 13:48:06
 * @FilePath: /FyPilot/applications/common/mavlink_telemetry.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include <rtthread.h>

#include "mavlink_telemetry.h"
#include "mavlink_uart_interface.h"
#include "../platform/mp_time.h"

/* -------------------------------------------------------------------------- */
/* Message handlers                                                           */
/* -------------------------------------------------------------------------- */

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
static void mavlink_handle_command_long(const mavlink_message_t *msg)
{
    mav_command_long_t packet;

    mavlink_msg_command_long_decode(msg, &packet.command_long);
    packet.timestamp_us = mp_time_now_us();

    mcn_publish(mav_command_topic, &packet);
}

/* -------------------------------------------------------------------------- */
/* Dispatcher                                                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief Dispatch a decoded MAVLink message to its handler.
 *
 * @param msg is the pointer to the decoded MAVLink message.
 *
 * @return none.
 *
 * @note This function runs in the telemetry thread context.
 */
static void mavlink_dispatch(const mavlink_message_t *msg)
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
            mavlink_handle_command_long(msg);
            break;

        default:
            break;
    }
}

/* -------------------------------------------------------------------------- */
/* Public API                                                                 */
/* -------------------------------------------------------------------------- */

/**
 * @brief Process one decoded MAVLink message from any transport.
 *
 * @param msg is the pointer to the decoded MAVLink message.
 *
 * @return none.
 *
 * @note The message is only dispatched; the transport is not touched.
 */
void mavlink_telemetry_process_message(const mavlink_message_t *msg)
{
    if (msg == RT_NULL)
    {
        return;
    }

    mavlink_dispatch(msg);
}

/**
 * @brief Telemetry thread entry: read MAVLink frames and dispatch them.
 *
 * @param parameter is the pointer to a mavlink_uart_t instance.
 *
 * @return none.
 *
 * @note This function blocks forever and should be used as an RT-Thread entry.
 */
void mavlink_telemetry_task(void *parameter)
{
    mavlink_uart_t *port = (mavlink_uart_t *)parameter;
    mavlink_message_t msg;

    if (port == RT_NULL)
    {
        return;
    }

    for (;;)
    {
        int result = mavlink_uart_read_message(port, &msg, RT_WAITING_FOREVER);

        if (result == 1)
        {
            mavlink_dispatch(&msg);
        }
        else if (result < 0)
        {
            rt_thread_mdelay(10);
        }
    }
}
