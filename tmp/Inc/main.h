/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED0_Pin GPIO_PIN_3
#define LED0_GPIO_Port GPIOE
#define LED1_Pin GPIO_PIN_4
#define LED1_GPIO_Port GPIOE
#define MOTOR3_Pin GPIO_PIN_0
#define MOTOR3_GPIO_Port GPIOA
#define MOTOR4_Pin GPIO_PIN_1
#define MOTOR4_GPIO_Port GPIOA
#define MOTOR5_Pin GPIO_PIN_2
#define MOTOR5_GPIO_Port GPIOA
#define MOTOR6_Pin GPIO_PIN_3
#define MOTOR6_GPIO_Port GPIOA
#define RSV_SPI1_SCK_Pin GPIO_PIN_5
#define RSV_SPI1_SCK_GPIO_Port GPIOA
#define RSV_SPI1_MISO_Pin GPIO_PIN_6
#define RSV_SPI1_MISO_GPIO_Port GPIOA
#define MOTOR1_Pin GPIO_PIN_0
#define MOTOR1_GPIO_Port GPIOB
#define MOTOR2_Pin GPIO_PIN_1
#define MOTOR2_GPIO_Port GPIOB
#define RSV_UART7_RX_Pin GPIO_PIN_7
#define RSV_UART7_RX_GPIO_Port GPIOE
#define RSV_UART7_TX_Pin GPIO_PIN_8
#define RSV_UART7_TX_GPIO_Port GPIOE
#define BMI270_CS_Pin GPIO_PIN_11
#define BMI270_CS_GPIO_Port GPIOE
#define BMI270_INT1_Pin GPIO_PIN_15
#define BMI270_INT1_GPIO_Port GPIOE
#define RSV_I2C2_SCL_Pin GPIO_PIN_10
#define RSV_I2C2_SCL_GPIO_Port GPIOB
#define RSV_I2C2_SDA_Pin GPIO_PIN_11
#define RSV_I2C2_SDA_GPIO_Port GPIOB
#define RSV_MAX7456_CS_Pin GPIO_PIN_12
#define RSV_MAX7456_CS_GPIO_Port GPIOB
#define RSV_SPI2_SCK_Pin GPIO_PIN_13
#define RSV_SPI2_SCK_GPIO_Port GPIOB
#define RSV_SPI2_MISO_Pin GPIO_PIN_14
#define RSV_SPI2_MISO_GPIO_Port GPIOB
#define RSV_SPI2_MOSI_Pin GPIO_PIN_15
#define RSV_SPI2_MOSI_GPIO_Port GPIOB
#define RSV_PINIO1_Pin GPIO_PIN_10
#define RSV_PINIO1_GPIO_Port GPIOD
#define RSV_PINIO2_Pin GPIO_PIN_11
#define RSV_PINIO2_GPIO_Port GPIOD
#define MOTOR7_Pin GPIO_PIN_12
#define MOTOR7_GPIO_Port GPIOD
#define MOTOR8_Pin GPIO_PIN_13
#define MOTOR8_GPIO_Port GPIOD
#define MOTOR9_Pin GPIO_PIN_14
#define MOTOR9_GPIO_Port GPIOD
#define MOTOR10_Pin GPIO_PIN_15
#define MOTOR10_GPIO_Port GPIOD
#define RSV_LED_STRIP_Pin GPIO_PIN_8
#define RSV_LED_STRIP_GPIO_Port GPIOA
#define RSV_UART1_TX_Pin GPIO_PIN_9
#define RSV_UART1_TX_GPIO_Port GPIOA
#define RSV_UART1_RX_Pin GPIO_PIN_10
#define RSV_UART1_RX_GPIO_Port GPIOA
#define BEEPER_Pin GPIO_PIN_15
#define BEEPER_GPIO_Port GPIOA
#define RSV_SPI1_MOSI_Pin GPIO_PIN_7
#define RSV_SPI1_MOSI_GPIO_Port GPIOD
#define RSV_SPI3_SCK_Pin GPIO_PIN_3
#define RSV_SPI3_SCK_GPIO_Port GPIOB
#define RSV_SPI3_MISO_Pin GPIO_PIN_4
#define RSV_SPI3_MISO_GPIO_Port GPIOB
#define RSV_SPI3_MOSI_Pin GPIO_PIN_5
#define RSV_SPI3_MOSI_GPIO_Port GPIOB
#define RSV_I2C1_SCL_Pin GPIO_PIN_6
#define RSV_I2C1_SCL_GPIO_Port GPIOB
#define RSV_I2C1_SDA_Pin GPIO_PIN_7
#define RSV_I2C1_SDA_GPIO_Port GPIOB
#define RSV_UART8_RX_Pin GPIO_PIN_0
#define RSV_UART8_RX_GPIO_Port GPIOE
#define RSV_UART8_TX_Pin GPIO_PIN_1
#define RSV_UART8_TX_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
