/**
 * @file mavlink_uart_interface.c
 * @brief RT-Thread UART transport for MAVLink v2.
 *
 * This file is the C/RT-Thread replacement for the original C++ POSIX
 * serial_port.cpp example.  It keeps the same responsibilities:
 *   - open/configure a UART
 *   - read bytes and feed them to the MAVLink parser
 *   - serialize outgoing MAVLink frames
 *
 * The MAVLink protocol library itself is platform independent; this file
 * is the only place that uses RT-Thread device APIs.
 */

#include "mavlink_uart_interface.h"

#include <string.h>

 /* RX indication */
static rt_err_t mavlink_uart_rx_ind(rt_device_t dev, rt_size_t size)
{
    mavlink_uart_t *port = (mavlink_uart_t *)dev->user_data;

    (void)size;

    if (port != RT_NULL)
    {
        rt_sem_release(&port->rx_sem);
    }

    return RT_EOK;
}


 /* Uart Init  */
int mavlink_uart_init(mavlink_uart_t *port, const char *uart_name, uint32_t baudrate)
{
    if (port == RT_NULL || uart_name == RT_NULL)
    {
        return -1;
    }

    rt_memset(port, 0, sizeof(*port));

    rt_strncpy(port->name, uart_name, sizeof(port->name) - 1u);
    port->name[sizeof(port->name) - 1u] = '\0';
    port->baudrate = baudrate;
    port->chan = MAVLINK_COMM_1;
    port->is_open = false;
    port->debug = false;

    if (rt_sem_init(&port->rx_sem, "mavrx", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        return -1;
    }

    if (rt_mutex_init(&port->tx_lock, "mavtx", RT_IPC_FLAG_PRIO) != RT_EOK)
    {
        rt_sem_detach(&port->rx_sem);
        return -1;
    }

    return 0;
}

 /* Uart DeInit  */
void mavlink_uart_deinit(mavlink_uart_t *port)
{
    if (port == RT_NULL)
    {
        return;
    }

    mavlink_uart_stop(port);
    rt_sem_detach(&port->rx_sem);
    rt_mutex_detach(&port->tx_lock);
}

 /* Uart Open  */
int mavlink_uart_start(mavlink_uart_t *port)
{
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;

    if (port == RT_NULL)
    {
        return -1;
    }

    if (port->is_open)
    {
        return 0;
    }

    port->dev = rt_device_find(port->name);
    if (port->dev == RT_NULL)
    {
        return -1;
    }

    config.baud_rate = port->baudrate;
    config.data_bits = DATA_BITS_8;
    config.stop_bits = STOP_BITS_1;
    config.parity = PARITY_NONE;
    config.bufsz = MAVLINK_UART_RX_BUFSZ;

    if (rt_device_control(port->dev, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK)
    {
        port->dev = RT_NULL;
        return -1;
    }

    port->dev->user_data = port;

    if (rt_device_open(port->dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX) != RT_EOK)
    {
        port->dev->user_data = RT_NULL;
        port->dev = RT_NULL;
        return -1;
    }

    if (rt_device_set_rx_indicate(port->dev, mavlink_uart_rx_ind) != RT_EOK)
    {
        rt_device_close(port->dev);
        port->dev->user_data = RT_NULL;
        port->dev = RT_NULL;
        return -1;
    }

    port->is_open = true;
    return 0;
}

 /* Uart Close */
void mavlink_uart_stop(mavlink_uart_t *port)
{
    if (port == RT_NULL || !port->is_open || port->dev == RT_NULL)
    {
        return;
    }

    rt_device_set_rx_indicate(port->dev, RT_NULL);
    rt_device_close(port->dev);
    port->dev->user_data = RT_NULL;
    port->dev = RT_NULL;
    port->is_open = false;
}

 /* Is Open  */
bool mavlink_uart_is_open(const mavlink_uart_t *port)
{
    return (port != RT_NULL) && port->is_open;
}

 /* Uart Read Message */
int mavlink_uart_read_message(mavlink_uart_t *port,
                              mavlink_message_t *message,
                              rt_int32_t timeout)
{
    uint8_t byte;
    rt_int32_t wait = timeout;

    if (port == RT_NULL || message == RT_NULL || !port->is_open || port->dev == RT_NULL)
    {
        return -1;
    }

    for (;;)
    {
        rt_ssize_t received = rt_device_read(port->dev, 0, &byte, 1);

        if (received == 1)
        {
            if (mavlink_parse_char(port->chan, byte, message, &port->status) == 1)
            {
                if (port->debug)
                {
                    rt_kprintf("MAVLink RX id=%u sys=%u comp=%u\n",
                               message->msgid, message->sysid, message->compid);
                }
                return 1;
            }
            continue;
        }

        if (received < 0)
        {
            return -1;
        }

        if (wait == 0)
        {
            return 0;
        }

        if (rt_sem_take(&port->rx_sem, wait) != RT_EOK)
        {
            return 0;
        }

        /* Drain everything currently available before blocking again. */
        wait = 0;
    }
}

 /* Uart write Message */
int mavlink_uart_write_bytes(mavlink_uart_t *port,
                             const uint8_t *data,
                             uint16_t len)
{
    rt_size_t sent = 0;

    if (port == RT_NULL || !port->is_open || port->dev == RT_NULL)
    {
        return -1;
    }

    if (data == RT_NULL && len != 0u)
    {
        return -1;
    }

    if (rt_mutex_take(&port->tx_lock, RT_WAITING_FOREVER) != RT_EOK)
    {
        return -1;
    }

    while (sent < len)
    {
        rt_ssize_t written = rt_device_write(port->dev, 0, data + sent, len - sent);

        if (written <= 0)
        {
            break;
        }

        sent += (rt_size_t)written;
    }

    rt_mutex_release(&port->tx_lock);

    return (int)sent;
}

 /*  */
int mavlink_uart_write_message(mavlink_uart_t *port,
                               const mavlink_message_t *message)
{
    uint8_t buffer[MAVLINK_MAX_PACKET_LEN];
    uint16_t length;

    if (port == RT_NULL || message == RT_NULL || !port->is_open)
    {
        return -1;
    }

    length = mavlink_msg_to_send_buffer(buffer, message);

    return mavlink_uart_write_bytes(port, buffer, length);
}
