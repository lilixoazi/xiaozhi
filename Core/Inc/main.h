/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   STM32F103C8T6 Health Monitor
  *
  * Hardware:
  *   - MCU:       STM32F103C8T6 @ 72MHz (HSE 8MHz + PLL x9)
  *   - Display:   0.96" OLED SSD1306 128x64 (I2C1: PB6=SCL, PB7=SDA)
  *   - IMU:       MPU6050 (I2C1 shared bus, AD0=GND -> 0x68)
  *   - Bio-sensor: MAX30102 (I2C1 shared bus, addr 0x57)
  *   - Bluetooth: HC-05 (USART1: PA9=TX, PA10=RX, 9600 baud)
  *   - Keys:      KEY1=PA4, KEY2=PA5, KEY3=PB4, KEY4=PB5 (active-low)
  *   - Debug:     ST-Link SWD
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
#include "stm32f1xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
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
void SystemClock_Config(void);
void MX_GPIO_Init(void);
void MX_I2C1_Init(void);
void MX_USART1_UART_Init(void);
void MX_TIM2_Init(void);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define KEY1_Pin GPIO_PIN_4
#define KEY1_GPIO_Port GPIOA
#define KEY2_Pin GPIO_PIN_5
#define KEY2_GPIO_Port GPIOA
#define KEY3_Pin GPIO_PIN_4
#define KEY3_GPIO_Port GPIOB
#define KEY4_Pin GPIO_PIN_5
#define KEY4_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* System clock constants */
#define HSE_VALUE       8000000U
#define HSI_VALUE       8000000U
#define SYSTEM_CLOCK    72000000U

/* I2C1 pin definitions */
#define I2C_SCL_PORT        GPIOB
#define I2C_SCL_PIN         GPIO_PIN_6
#define I2C_SDA_PORT        GPIOB
#define I2C_SDA_PIN         GPIO_PIN_7

/* USART1 pin definitions */
#define UART_TX_PORT        GPIOA
#define UART_TX_PIN         GPIO_PIN_9
#define UART_RX_PORT        GPIOA
#define UART_RX_PIN         GPIO_PIN_10

/* KEY pin definitions (match CubeMX naming) */
#define KEY1_PORT           GPIOA
#define KEY1_PIN            GPIO_PIN_4
#define KEY2_PORT           GPIOA
#define KEY2_PIN            GPIO_PIN_5
#define KEY3_PORT           GPIOB
#define KEY3_PIN            GPIO_PIN_4
#define KEY4_PORT           GPIOB
#define KEY4_PIN            GPIO_PIN_5

/* External peripheral handles */
extern I2C_HandleTypeDef   hi2c1;
extern UART_HandleTypeDef  huart1;
extern TIM_HandleTypeDef   htim2;

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
