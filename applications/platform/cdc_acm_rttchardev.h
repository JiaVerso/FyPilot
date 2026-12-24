/*
 * Copyright (c) 2025, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef CDC_ACM_RTTCHARDEV_H
#define CDC_ACM_RTTCHARDEV_H

#include <stdint.h>
#include <stm32h7xx.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Register the CherryUSB CDC ACM descriptors and the RT-Thread "usb-acm0"
 * character device, then initialize the USB device controller.
 */
void cdc_acm_chardev_init(uint8_t busid, uintptr_t reg_base);

#ifdef __cplusplus
}
#endif

#endif /* CDC_ACM_RTTCHARDEV_H */
