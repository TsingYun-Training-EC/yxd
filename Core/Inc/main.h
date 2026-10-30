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
#define UART8_BAUDRATE 115200
#define UART10_BAUDRATE 921600
#define UART5_BAUDRATE 100000
#define UART1_BAUDRATE 115200
#define UART7_BAUDRATE 921600
#define UART9_BAUDRATE 115200
#define UART2_BAUDRATE 921600
#define UART3_BAUDRATE 921600

/* USER CODE BEGIN Private defines */

#undef UART1_BAUDRATE
#undef UART7_BAUDRATE
#undef UART8_BAUDRATE
#undef UART9_BAUDRATE
#undef UART10_BAUDRATE
#undef UART5_BAUDRATE
#undef UART2_BAUDRATE
#undef UART3_BAUDRATE

// 使用用户定义的UART波特率常量
#include "../../User/Config/UART_Config.h"

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
