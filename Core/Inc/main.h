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
#include "stm32f1xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define TFT_DC_Pin GPIO_PIN_0
#define TFT_DC_GPIO_Port GPIOA
#define TFT_RST_Pin GPIO_PIN_1
#define TFT_RST_GPIO_Port GPIOA
#define TFT_CS_Pin GPIO_PIN_4
#define TFT_CS_GPIO_Port GPIOA
#define BT1_Pin GPIO_PIN_1
#define BT1_GPIO_Port GPIOB
#define BCCU_Pin GPIO_PIN_10
#define BCCU_GPIO_Port GPIOB
#define BUCK_SD_Pin GPIO_PIN_11
#define BUCK_SD_GPIO_Port GPIOB
#define BT5_Pin GPIO_PIN_12
#define BT5_GPIO_Port GPIOB
#define BT4_Pin GPIO_PIN_13
#define BT4_GPIO_Port GPIOB
#define BT3_Pin GPIO_PIN_14
#define BT3_GPIO_Port GPIOB
#define BT2_Pin GPIO_PIN_15
#define BT2_GPIO_Port GPIOB
#define BUCK_IN_Pin GPIO_PIN_8
#define BUCK_IN_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
