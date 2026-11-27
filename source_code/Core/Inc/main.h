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

#include "stm32f4xx_ll_adc.h"
#include "stm32f4xx_ll_dma.h"
#include "stm32f4xx_ll_rcc.h"
#include "stm32f4xx_ll_bus.h"
#include "stm32f4xx_ll_system.h"
#include "stm32f4xx_ll_exti.h"
#include "stm32f4xx_ll_cortex.h"
#include "stm32f4xx_ll_utils.h"
#include "stm32f4xx_ll_pwr.h"
#include "stm32f4xx_ll_spi.h"
#include "stm32f4xx_ll_tim.h"
#include "stm32f4xx_ll_usart.h"
#include "stm32f4xx_ll_gpio.h"

#if defined(USE_FULL_ASSERT)
#include "stm32_assert.h"
#endif /* USE_FULL_ASSERT */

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
#define BUZZER_Pin LL_GPIO_PIN_13
#define BUZZER_GPIO_Port GPIOC
#define N_B_LED_Pin LL_GPIO_PIN_0
#define N_B_LED_GPIO_Port GPIOC
#define RC_TX_Pin LL_GPIO_PIN_2
#define RC_TX_GPIO_Port GPIOA
#define RC_RX_Pin LL_GPIO_PIN_3
#define RC_RX_GPIO_Port GPIOA
#define ICM42688_SPI1_CS_Pin LL_GPIO_PIN_4
#define ICM42688_SPI1_CS_GPIO_Port GPIOA
#define ICM42688_SPI1_SCK_Pin LL_GPIO_PIN_5
#define ICM42688_SPI1_SCK_GPIO_Port GPIOA
#define ICM42688_SPI1_MISO_Pin LL_GPIO_PIN_6
#define ICM42688_SPI1_MISO_GPIO_Port GPIOA
#define ICM42688_SPI1_MOSI_Pin LL_GPIO_PIN_7
#define ICM42688_SPI1_MOSI_GPIO_Port GPIOA
#define ICM42688_INT2_Pin LL_GPIO_PIN_4
#define ICM42688_INT2_GPIO_Port GPIOC
#define ICM42688_INT2_EXTI_IRQn EXTI4_IRQn
#define V_BAT_Pin LL_GPIO_PIN_5
#define V_BAT_GPIO_Port GPIOC
#define ESC_M8_Pin LL_GPIO_PIN_1
#define ESC_M8_GPIO_Port GPIOB
#define FLASH_SPI2_CS_Pin LL_GPIO_PIN_12
#define FLASH_SPI2_CS_GPIO_Port GPIOB
#define SPI2_SCK_Pin LL_GPIO_PIN_13
#define SPI2_SCK_GPIO_Port GPIOB
#define SPI2_MISO_Pin LL_GPIO_PIN_14
#define SPI2_MISO_GPIO_Port GPIOB
#define SPI2_MOSI_Pin LL_GPIO_PIN_15
#define SPI2_MOSI_GPIO_Port GPIOB
#define ESC_M1_Pin LL_GPIO_PIN_6
#define ESC_M1_GPIO_Port GPIOC
#define ESC_M2_Pin LL_GPIO_PIN_7
#define ESC_M2_GPIO_Port GPIOC
#define ESC_M3_Pin LL_GPIO_PIN_8
#define ESC_M3_GPIO_Port GPIOC
#define ESC_M4_Pin LL_GPIO_PIN_9
#define ESC_M4_GPIO_Port GPIOC
#define ESC_M5_Pin LL_GPIO_PIN_8
#define ESC_M5_GPIO_Port GPIOA
#define ESC_M6_Pin LL_GPIO_PIN_9
#define ESC_M6_GPIO_Port GPIOA
#define ESC_M7_Pin LL_GPIO_PIN_10
#define ESC_M7_GPIO_Port GPIOA
#define DEBUG_TX_Pin LL_GPIO_PIN_12
#define DEBUG_TX_GPIO_Port GPIOC
#define DEBUG_RX_Pin LL_GPIO_PIN_2
#define DEBUG_RX_GPIO_Port GPIOD
#define N_R_LED_Pin LL_GPIO_PIN_9
#define N_R_LED_GPIO_Port GPIOB
#ifndef NVIC_PRIORITYGROUP_0
#define NVIC_PRIORITYGROUP_0         ((uint32_t)0x00000007) /*!< 0 bit  for pre-emption priority,
                                                                 4 bits for subpriority */
#define NVIC_PRIORITYGROUP_1         ((uint32_t)0x00000006) /*!< 1 bit  for pre-emption priority,
                                                                 3 bits for subpriority */
#define NVIC_PRIORITYGROUP_2         ((uint32_t)0x00000005) /*!< 2 bits for pre-emption priority,
                                                                 2 bits for subpriority */
#define NVIC_PRIORITYGROUP_3         ((uint32_t)0x00000004) /*!< 3 bits for pre-emption priority,
                                                                 1 bit  for subpriority */
#define NVIC_PRIORITYGROUP_4         ((uint32_t)0x00000003) /*!< 4 bits for pre-emption priority,
                                                                 0 bit  for subpriority */
#endif

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
