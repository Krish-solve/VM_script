/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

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
#define SPI_CLR_4_Pin GPIO_PIN_2
#define SPI_CLR_4_GPIO_Port GPIOE
#define SPI_CLR_3_Pin GPIO_PIN_3
#define SPI_CLR_3_GPIO_Port GPIOE
#define SPI_CLR_2_Pin GPIO_PIN_4
#define SPI_CLR_2_GPIO_Port GPIOE
#define SPI_CLR_1_Pin GPIO_PIN_5
#define SPI_CLR_1_GPIO_Port GPIOE
#define DAC_CS_4_Pin GPIO_PIN_6
#define DAC_CS_4_GPIO_Port GPIOE
#define AN_OUT_MOD_3_Pin GPIO_PIN_13
#define AN_OUT_MOD_3_GPIO_Port GPIOC
#define DAC_CS_3_Pin GPIO_PIN_0
#define DAC_CS_3_GPIO_Port GPIOC
#define DAC_CS_2_Pin GPIO_PIN_1
#define DAC_CS_2_GPIO_Port GPIOC
#define DAC_CS_1_Pin GPIO_PIN_2
#define DAC_CS_1_GPIO_Port GPIOC
#define AN_OUT_MOD_2_Pin GPIO_PIN_3
#define AN_OUT_MOD_2_GPIO_Port GPIOC
#define A1_S1_Pin GPIO_PIN_4
#define A1_S1_GPIO_Port GPIOC
#define A1_S3_Pin GPIO_PIN_5
#define A1_S3_GPIO_Port GPIOC
#define A1_S2_Pin GPIO_PIN_0
#define A1_S2_GPIO_Port GPIOB
#define A2_S1_Pin GPIO_PIN_1
#define A2_S1_GPIO_Port GPIOB
#define A2_S3_Pin GPIO_PIN_2
#define A2_S3_GPIO_Port GPIOB
#define A2_S2_Pin GPIO_PIN_7
#define A2_S2_GPIO_Port GPIOE
#define A3_S1_Pin GPIO_PIN_8
#define A3_S1_GPIO_Port GPIOE
#define A3_S3_Pin GPIO_PIN_9
#define A3_S3_GPIO_Port GPIOE
#define A3_S2_Pin GPIO_PIN_10
#define A3_S2_GPIO_Port GPIOE
#define A4_S1_Pin GPIO_PIN_11
#define A4_S1_GPIO_Port GPIOE
#define A4_S3_Pin GPIO_PIN_12
#define A4_S3_GPIO_Port GPIOE
#define A4_S2_Pin GPIO_PIN_13
#define A4_S2_GPIO_Port GPIOE
#define A5_S1_Pin GPIO_PIN_14
#define A5_S1_GPIO_Port GPIOE
#define A5_S3_Pin GPIO_PIN_15
#define A5_S3_GPIO_Port GPIOE
#define A5_S2_Pin GPIO_PIN_10
#define A5_S2_GPIO_Port GPIOB
#define AN_OUT_MOD_1_Pin GPIO_PIN_11
#define AN_OUT_MOD_1_GPIO_Port GPIOB
#define SPI_2_CS_Pin GPIO_PIN_12
#define SPI_2_CS_GPIO_Port GPIOB
#define A6_S1_Pin GPIO_PIN_8
#define A6_S1_GPIO_Port GPIOD
#define A6_S3_Pin GPIO_PIN_9
#define A6_S3_GPIO_Port GPIOD
#define A6_S2_Pin GPIO_PIN_10
#define A6_S2_GPIO_Port GPIOD
#define A7_S1_Pin GPIO_PIN_11
#define A7_S1_GPIO_Port GPIOD
#define A7_S3_Pin GPIO_PIN_12
#define A7_S3_GPIO_Port GPIOD
#define A7_S2_Pin GPIO_PIN_13
#define A7_S2_GPIO_Port GPIOD
#define A8_S1_Pin GPIO_PIN_14
#define A8_S1_GPIO_Port GPIOD
#define A8_S3_Pin GPIO_PIN_15
#define A8_S3_GPIO_Port GPIOD
#define A8_S2_Pin GPIO_PIN_6
#define A8_S2_GPIO_Port GPIOC
#define GREEN_LED_Pin GPIO_PIN_7
#define GREEN_LED_GPIO_Port GPIOC
#define DIP_SW_8_Pin GPIO_PIN_8
#define DIP_SW_8_GPIO_Port GPIOC
#define DIP_SW_7_Pin GPIO_PIN_9
#define DIP_SW_7_GPIO_Port GPIOC
#define USART1_RTS_Pin GPIO_PIN_8
#define USART1_RTS_GPIO_Port GPIOA
#define DIP_SW_6_Pin GPIO_PIN_11
#define DIP_SW_6_GPIO_Port GPIOA
#define DIP_SW_5_Pin GPIO_PIN_12
#define DIP_SW_5_GPIO_Port GPIOA
#define DIP_SW_4_Pin GPIO_PIN_15
#define DIP_SW_4_GPIO_Port GPIOA
#define DIP_SW_3_Pin GPIO_PIN_10
#define DIP_SW_3_GPIO_Port GPIOC
#define DIP_SW_2_Pin GPIO_PIN_11
#define DIP_SW_2_GPIO_Port GPIOC
#define DIP_SW_1_Pin GPIO_PIN_12
#define DIP_SW_1_GPIO_Port GPIOC
#define DIG_IN_1_Pin GPIO_PIN_0
#define DIG_IN_1_GPIO_Port GPIOD
#define DIG_IN_2_Pin GPIO_PIN_1
#define DIG_IN_2_GPIO_Port GPIOD
#define DIG_IN_3_Pin GPIO_PIN_2
#define DIG_IN_3_GPIO_Port GPIOD
#define DIG_IN_4_Pin GPIO_PIN_3
#define DIG_IN_4_GPIO_Port GPIOD
#define DIG_IN_5_Pin GPIO_PIN_4
#define DIG_IN_5_GPIO_Port GPIOD
#define DIG_IN_6_Pin GPIO_PIN_5
#define DIG_IN_6_GPIO_Port GPIOD
#define DIG_IN_7_Pin GPIO_PIN_6
#define DIG_IN_7_GPIO_Port GPIOD
#define DIG_IN_8_Pin GPIO_PIN_7
#define DIG_IN_8_GPIO_Port GPIOD
#define AN_OUT_MOD_4_Pin GPIO_PIN_4
#define AN_OUT_MOD_4_GPIO_Port GPIOB
#define DIG_OUT_6_Pin GPIO_PIN_6
#define DIG_OUT_6_GPIO_Port GPIOB
#define DIG_OUT_4_Pin GPIO_PIN_7
#define DIG_OUT_4_GPIO_Port GPIOB
#define DIG_OUT_2_Pin GPIO_PIN_8
#define DIG_OUT_2_GPIO_Port GPIOB
#define DIG_OUT_3_Pin GPIO_PIN_9
#define DIG_OUT_3_GPIO_Port GPIOB
#define DIG_OUT_5_Pin GPIO_PIN_0
#define DIG_OUT_5_GPIO_Port GPIOE
#define DIG_OUT_1_Pin GPIO_PIN_1
#define DIG_OUT_1_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */
/* USER CODE BEGIN Private defines */
uint32_t SilenceTimer_Function(void *pArg);
void SilenceTimerReset_Function(void *pArg);
uint32_t Get_22bit_ID(void);
void clear_uart_buffer(void);
void reset_vm_frame(void);
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
