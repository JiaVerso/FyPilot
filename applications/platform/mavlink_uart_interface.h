/*
 * @Author: Jack Shaw 2870998241@qq.com
 * @Date: 2026-12-11 14:08:43
 * @LastEditors: Jack Shaw 2870998241@qq.com
 * @LastEditTime: 2026-12-30 09:25:19
 * @FilePath: /FyPilot/applications/platform/mavlink_uart_interface.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/**
 * @file mavlink_uart_interface.h
 * @brief RT-Thread UART transport for MAVLink v2.
 */

#ifndef MAVLINK_UART_INTERFACE_H
#define MAVLINK_UART_INTERFACE_H

#include <stdint.h>
#include <stdbool.h>

#include <rtthread.h>
#include <rtdevice.h>

#include "mavlink_config.h"
#include "../middleware/mavlink/c_library_v2/common/mavlink.h"

typedef struct
{
    rt_device_t dev;
    struct rt_semaphore rx_sem;
    struct rt_mutex tx_lock;
    mavlink_status_t status;
    uint8_t chan;
    uint32_t baudrate;
    char name[RT_NAME_MAX];
    uint8_t tx_buf[MAVLINK_MAX_PACKET_LEN];
    bool is_open;
    bool debug;
} mavlink_uart_t;

int mavlink_uart_init(mavlink_uart_t *port, const char *uart_name, uint32_t baudrate);
int mavlink_CDC_init(mavlink_uart_t *port, const char *uart_name);
int mavlink_cdc_start(mavlink_uart_t *port);

int mavlink_uart_start(mavlink_uart_t *port);
void mavlink_uart_stop(mavlink_uart_t *port);
void mavlink_uart_deinit(mavlink_uart_t *port);

int mavlink_uart_read_message(mavlink_uart_t *port,
                              mavlink_message_t *message,
                              rt_int32_t timeout);
int mavlink_uart_write_bytes(mavlink_uart_t *port,
                             const uint8_t *data,
                             uint16_t len);
bool mavlink_uart_is_open(const mavlink_uart_t *port);

bool mavlink_cdc_is_open(const mavlink_uart_t *port);

#endif /* MAVLINK_UART_INTERFACE_H */
