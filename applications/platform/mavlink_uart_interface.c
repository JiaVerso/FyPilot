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
static rt_err_t mavlink_port_rx_ind(rt_device_t dev, rt_size_t size)
{
    mavlink_uart_t *port = (mavlink_uart_t *)dev->user_data;
    (void)size;

    if (port != RT_NULL)
    {
        rt_sem_release(&port->rx_sem);
    }

    return RT_EOK;
}

 /* Uart Init */
int mavlink_uart_init(mavlink_uart_t *port, const char *uart_name, uint32_t baudrate)
{
    if (port == RT_NULL || uart_name == RT_NULL)
    {
        return -1;
    }

    rt_strncpy(port->name, uart_name, sizeof(port->name));

    port->baudrate = baudrate;
    port->chan = MAVLINK_COMM_1;
    port->is_open = false;
    port->debug = false;

    if (rt_sem_init(&port->rx_sem, "mav_rx", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        return -1;
    }

    if (rt_mutex_init(&port->tx_lock, "mav_tx", RT_IPC_FLAG_PRIO) != RT_EOK)
    {
        rt_sem_detach(&port->rx_sem);
        return -1;
    }

    return 0;
}

 /* Uart Init */
int mavlink_CDC_init(mavlink_uart_t *port, const char *uart_name)
{
    if (port == RT_NULL || uart_name == RT_NULL)
    {
        return -1;
    }

    rt_strncpy(port->name, uart_name, sizeof(port->name));

    if (rt_sem_init(&port->rx_sem, "mav_rx", 0, RT_IPC_FLAG_FIFO) != RT_EOK)
    {
        return -1;
    }

    if (rt_mutex_init(&port->tx_lock, "mav_tx", RT_IPC_FLAG_PRIO) != RT_EOK)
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

    port->dev = rt_device_find(port->name);

    config.baud_rate = port->baudrate;
    config.bufsz     = 1024;

    port->dev->user_data = port;

    if (rt_device_control(port->dev, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK)
    {
        port->dev = RT_NULL;
        return -1;
    }

    /* DMA 接收 */
    if (rt_device_open(port->dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX | RT_DEVICE_FLAG_DMA_TX) != RT_EOK)
    {
        port->dev = RT_NULL;
        return -1;
    }

    /* 设置接收回调函数 */
    if (rt_device_set_rx_indicate(port->dev, mavlink_port_rx_ind) != RT_EOK)
    {
        rt_device_close(port->dev);
        port->dev = RT_NULL;
        return -1;
    }

    port->is_open = true;
    return 0;
}

 /* USB CDC Open  */
int mavlink_cdc_start(mavlink_uart_t *port)
{
    port->dev = rt_device_find(port->name);

    /* open() 内部会等待 USB 被主机枚举 */
    if (rt_device_open(port->dev, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
    {
        port->dev = RT_NULL;
        return -1;
    }

    if (rt_device_set_rx_indicate(port->dev, mavlink_port_rx_ind) != RT_EOK)
    {
        rt_device_close(port->dev);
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

 /* CDC Is Open  */
bool mavlink_cdc_is_open(const mavlink_uart_t *port)
{
    return (port != RT_NULL) && port->is_open;
}

 /**
 * @brief This function will read message from mavlink uart.
 *
 * @param port is the pointer of device driver structure.
 *
 * @param message is the position when reading.
 *
 * @param timeout is the timeout for reading.
 *
 * @return the actually read size on successful, otherwise 0 will be returned.
 *
 * @note the unit of size/pos is a block for block device.
 */
int mavlink_uart_read_message(mavlink_uart_t *port,
                              mavlink_message_t *message,
                              rt_int32_t timeout)
{
    static uint8_t rx_buffer[MAVLINK_UART_RX_BUFSZ];

    if (!port->is_open || message == RT_NULL)
    {
        return -1;
    }

    rt_tick_t start = rt_tick_get();
    rt_tick_t total = (timeout < 0) ? RT_WAITING_FOREVER
                          : rt_tick_from_millisecond((rt_uint32_t)timeout);

    for (;;)
    {
        rt_ssize_t bytes_read = rt_device_read(port->dev, 0, &rx_buffer, 1);
        if (bytes_read > 0)
        {
            /* 收到一条完整 MAVLink 消息 */
            for (rt_ssize_t i = 0; i < bytes_read; i++)
            {
                if (mavlink_parse_char(port->chan, rx_buffer[i],
                                       message, &port->status) == 1)
                {
                    return 1;          
                }
            }
            continue;
        } 

        /* 超时处理 */
        rt_tick_t elapsed = rt_tick_get() - start;
        if (elapsed >= total)
            return 0;

        if (rt_sem_take(&port->rx_sem, total - elapsed) != RT_EOK)
            return 0;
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

    rt_mutex_take(&port->tx_lock, RT_WAITING_FOREVER);

    rt_device_write(port->dev, 0, data, len);

    rt_mutex_release(&port->tx_lock);

    return (int)sent;
}
