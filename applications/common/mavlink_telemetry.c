/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-24 09:38:32
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-24 19:31:20
 * @FilePath: /FyPilot/applications/common/mavlink_telemetry.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-11 14:09:10
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-24 18:39:51
 * @FilePath: /FyPilot/applications/common/mavlink_telemetry.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include <rtthread.h>

#include "mavlink_telemetry.h"
#include "mavlink_uart_interface.h"
#include "../platform/mp_time.h"

static bool started;
static mavlink_uart_t mav_port;
static struct rt_thread mavlink_thread;
static uint8_t mavlink_stack[4096];

static uint32_t last_heartbeat;                 /* HEARTBEAT       -- (1HZ) */ 
static uint32_t last_attitude;                  /* ATTITUDE        -- (20HZ) */
static uint32_t last_rc;                        /* RC CHANNELS     -- (10HZ) */
static uint32_t last_sys_status;                /* SYS STATUS      -- (1HZ) */
static uint32_t last_battery_status;            /* BATTERY STATUS  -- (1HZ) */
static uint32_t last_global_pos;                /* GLOBAL POSITION -- (5HZ) */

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

static void send_heartbeat(mavlink_uart_t *port)
{
    mavlink_message_t msg;
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t len;

    mavlink_msg_heartbeat_pack(1, 1, &msg, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, 0, 0, 0);

    /* 序列化字节流 */
    len = mavlink_msg_to_send_buffer(buf, &msg);

    rt_mutex_take(&port->tx_lock, RT_WAITING_FOREVER);
    mavlink_uart_write_bytes(port, buf, len);
    rt_mutex_release(&port->tx_lock);
}

static void send_attitude(mavlink_uart_t *port)
{
    (void)port;
}

static void send_rc(mavlink_uart_t *port)
{
    (void)port;
}

static void send_sys_status(mavlink_uart_t *port)
{
    (void)port;
}

static void send_battery_status(mavlink_uart_t *port)
{
    (void)port;
}

static void send_global_pos(mavlink_uart_t *port)
{
    (void)port;
}

static void mavlink_thread_entry(void *paragram)
{
    (void)paragram;

    mavlink_cdc_start(&mav_port);

    while (1)
    {
        rt_tick_t now = rt_tick_get();
        
        if ((now - last_heartbeat) >= 100)                   /* 1HZ */
        {
            send_heartbeat(&mav_port);
            last_heartbeat = now;
        }

        if ((now - last_attitude) >= 5)                     /* 20HZ */
        {
            send_attitude(&mav_port);
            last_attitude = now;
        }

        if ((now - last_rc) >= 10)                           /* 10HZ */
        {
            send_rc(&mav_port);
            last_rc = now;
        }

        if ((now - last_sys_status) >= 100)                   /* 1HZ */
        {
            send_sys_status(&mav_port);
            last_sys_status = now;
        }

        if ((now - last_battery_status) >= 100)              /* 1HZ */
        {
            send_battery_status(&mav_port);
            last_battery_status = now;
        }

        if ((now - last_global_pos) >= 20)                   /* 5HZ */
        {
            send_global_pos(&mav_port);
            last_global_pos = now;
        }

        rt_thread_mdelay(10);
    }
}

rt_err_t mp_telemetry_start(void)
{
    if (started)
        return -RT_EBUSY;

    rt_err_t err = rt_thread_init(&mavlink_thread, "mavlink",
                       mavlink_thread_entry, RT_NULL,
                       mavlink_stack, sizeof(mavlink_stack),
                       12, 10);

    if (err != RT_EOK)
    {
        return err;
    }

    /* 初始化 USB、注册描述符和 usb-acm0 */
    cdc_acm_chardev_init(0, USB_OTG_FS_PERIPH_BASE);
    mavlink_CDC_init(&mav_port, "usb-acm0");

    err = rt_thread_startup(&mavlink_thread);
    if (err != RT_EOK)
    {
        rt_thread_detach(&mavlink_thread);
        return err;
    }

    started = true;
    return RT_EOK;
}
