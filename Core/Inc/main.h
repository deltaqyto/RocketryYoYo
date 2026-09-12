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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define LED_R_Pin GPIO_PIN_13
#define LED_R_GPIO_Port GPIOC
#define LED_G_Pin GPIO_PIN_14
#define LED_G_GPIO_Port GPIOC
#define LED_B_Pin GPIO_PIN_15
#define LED_B_GPIO_Port GPIOC
#define Current_Sense_Pin GPIO_PIN_0
#define Current_Sense_GPIO_Port GPIOC
#define Pyro_A_Pin GPIO_PIN_2
#define Pyro_A_GPIO_Port GPIOC
#define Pyro_Sense_A_Pin GPIO_PIN_3
#define Pyro_Sense_A_GPIO_Port GPIOC
#define Pyro_B_Pin GPIO_PIN_1
#define Pyro_B_GPIO_Port GPIOA
#define Pyro_Sense_B_Pin GPIO_PIN_2
#define Pyro_Sense_B_GPIO_Port GPIOA
#define Flash_Select_Pin GPIO_PIN_3
#define Flash_Select_GPIO_Port GPIOA
#define GPS_PPS_Pin GPIO_PIN_4
#define GPS_PPS_GPIO_Port GPIOA
#define Voltage_Sense_Pin GPIO_PIN_4
#define Voltage_Sense_GPIO_Port GPIOC
#define Potentiometer_Pin GPIO_PIN_5
#define Potentiometer_GPIO_Port GPIOC
#define Pyro_D_Pin GPIO_PIN_12
#define Pyro_D_GPIO_Port GPIOB
#define Pyro_Sense_D_Pin GPIO_PIN_13
#define Pyro_Sense_D_GPIO_Port GPIOB
#define Pyro_C_Pin GPIO_PIN_14
#define Pyro_C_GPIO_Port GPIOB
#define Servo_PWM_Pin GPIO_PIN_15
#define Servo_PWM_GPIO_Port GPIOB
#define SD_select_Pin GPIO_PIN_6
#define SD_select_GPIO_Port GPIOC
#define IMU_INT_Pin GPIO_PIN_7
#define IMU_INT_GPIO_Port GPIOC
#define Pyro_Sense_C_Pin GPIO_PIN_8
#define Pyro_Sense_C_GPIO_Port GPIOC
#define Servo_Enable_Pin GPIO_PIN_9
#define Servo_Enable_GPIO_Port GPIOA
#define IMU_Select_Pin GPIO_PIN_10
#define IMU_Select_GPIO_Port GPIOA
#define IMU_INT2_Pin GPIO_PIN_13
#define IMU_INT2_GPIO_Port GPIOA
#define Mag_Select_Pin GPIO_PIN_14
#define Mag_Select_GPIO_Port GPIOA
#define Mag_INT_Pin GPIO_PIN_15
#define Mag_INT_GPIO_Port GPIOA
#define Radio_INT_Pin GPIO_PIN_4
#define Radio_INT_GPIO_Port GPIOB
#define Radio_CE_Pin GPIO_PIN_5
#define Radio_CE_GPIO_Port GPIOB
#define Radio_Select_Pin GPIO_PIN_9
#define Radio_Select_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
