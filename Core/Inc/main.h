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

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);
extern TIM_HandleTypeDef htim6;

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define PWM_RR_Pin GPIO_PIN_8
#define PWM_RR_GPIO_Port GPIOA
#define PWM_RL_Pin GPIO_PIN_9
#define PWM_RL_GPIO_Port GPIOA
#define PWM_FR_Pin GPIO_PIN_10
#define PWM_FR_GPIO_Port GPIOA
#define PWM_FL_Pin GPIO_PIN_11
#define PWM_FL_GPIO_Port GPIOA
#define MOTOR_FL_IN1_Pin GPIO_PIN_0
#define MOTOR_FL_IN1_GPIO_Port GPIOC
#define MOTOR_FL_IN2_Pin GPIO_PIN_1
#define MOTOR_FL_IN2_GPIO_Port GPIOC
#define MOTOR_FR_IN3_Pin GPIO_PIN_2
#define MOTOR_FR_IN3_GPIO_Port GPIOC
#define MOTOR_FR_IN4_Pin GPIO_PIN_3
#define MOTOR_FR_IN4_GPIO_Port GPIOC
#define MOTOR_RR_IN1_Pin GPIO_PIN_9
#define MOTOR_RR_IN1_GPIO_Port GPIOB
#define MOTOR_RR_IN2_Pin GPIO_PIN_8
#define MOTOR_RR_IN2_GPIO_Port GPIOB
#define MOTOR_RL_IN3_Pin GPIO_PIN_9
#define MOTOR_RL_IN3_GPIO_Port GPIOC
#define MOTOR_RL_IN4_Pin GPIO_PIN_8
#define MOTOR_RL_IN4_GPIO_Port GPIOC
#define ENC_FL_A_Pin GPIO_PIN_15
#define ENC_FL_A_GPIO_Port GPIOA
#define ENC_FL_B_Pin GPIO_PIN_3
#define ENC_FL_B_GPIO_Port GPIOB
#define ENC_FR_A_Pin GPIO_PIN_0
#define ENC_FR_A_GPIO_Port GPIOA
#define ENC_FR_B_Pin GPIO_PIN_1
#define ENC_FR_B_GPIO_Port GPIOA
#define ENC_RL_A_Pin GPIO_PIN_6
#define ENC_RL_A_GPIO_Port GPIOB
#define ENC_RL_B_Pin GPIO_PIN_7
#define ENC_RL_B_GPIO_Port GPIOB
#define ENC_RR_A_Pin GPIO_PIN_6
#define ENC_RR_A_GPIO_Port GPIOC
#define ENC_RR_B_Pin GPIO_PIN_7
#define ENC_RR_B_GPIO_Port GPIOC
#define US_TRIG_Pin GPIO_PIN_10
#define US_TRIG_GPIO_Port GPIOC
#define US_ECHO_Pin GPIO_PIN_11
#define US_ECHO_GPIO_Port GPIOC
#define TCRT_OUT1_Pin GPIO_PIN_13
#define TCRT_OUT1_GPIO_Port GPIOB
#define TCRT_OUT2_Pin GPIO_PIN_14
#define TCRT_OUT2_GPIO_Port GPIOB
#define TCRT_OUT3_Pin GPIO_PIN_15
#define TCRT_OUT3_GPIO_Port GPIOB
#define TCRT_OUT4_Pin GPIO_PIN_1
#define TCRT_OUT4_GPIO_Port GPIOB
#define TCRT_OUT5_Pin GPIO_PIN_2
#define TCRT_OUT5_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
