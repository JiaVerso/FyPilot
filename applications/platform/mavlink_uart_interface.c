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

/**
 * @brief Initialize a MAVLink UART transport instance.
 *
 * @param port is the pointer to the MAVLink UART instance.
 * @param uart_name is the RT-Thread UART device name, such as "uart2".
 * @param baudrate is the UART baud rate.
 *
 * @return 0 on success, otherwise -1 will be returned.
 *
 * @note This function only initializes semaphores and mutex; call
 *       mavlink_uart_start() to open the UART.
 */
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

/**
 * @brief Open and configure the MAVLink UART with DMA RX and DMA TX.
 *
 * @param port is the pointer to the MAVLink UART instance.
 *
 * @return 0 on success, otherwise -1 will be returned.
 *
 * @note The UART device must be enabled in the BSP with DMA RX/TX support.
 */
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
    if (rt_device_set_rx_indicate(port->dev, mavlink_uart_rx_ind) != RT_EOK)
    {
        rt_device_close(port->dev);
        port->dev = RT_NULL;
        return -1;
    }

    port->is_open = true;
    return 0;
}

/**
 * @brief Close the MAVLink UART and release the RX callback.
 *
 * @param port is the pointer to the MAVLink UART instance.
 *
 * @return none.
 *
 * @note It is safe to call this function when the UART is not open.
 */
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

/**
 * @brief Read and parse one MAVLink message from the UART.
 *
 * @param port is the pointer to the MAVLink UART instance.
 * @param message is the output buffer for the decoded MAVLink message.
 * @param timeout is the timeout in milliseconds; a negative value waits forever.
 *
 * @return 1 if a complete message was parsed, 0 on timeout, otherwise -1.
 *
 * @note This function blocks the calling thread while waiting for data.
 */
int mavlink_uart_read_message(mavlink_uart_t *port,
                              mavlink_message_t *message,
                              rt_int32_t timeout)
{
    static uint8_t rx_buffer[MAVLINK_UART_RX_BUFSZ];
    uint32_t wait = timeout;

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

/**
 * @brief Write raw bytes to the MAVLink UART.
 *
 * @param port is the pointer to the MAVLink UART instance.
 * @param data is the buffer to send.
 * @param len is the number of bytes to send.
 *
 * @return the number of bytes written on success, otherwise -1.
 *
 * @note This function is protected by the TX mutex.
 */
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
