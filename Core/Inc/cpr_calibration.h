#ifndef CPR_CALIBRATION_H
#define CPR_CALIBRATION_H

#include "stm32f4xx_hal.h"

typedef enum
{
  CPR_WHEEL_FL = 0,
  CPR_WHEEL_FR,
  CPR_WHEEL_RL,
  CPR_WHEEL_RR,
  CPR_WHEEL_TOTAL
} CprWheel;

void CprCalibration_Init(UART_HandleTypeDef *uart,
                         TIM_HandleTypeDef *left_front_timer,
                         TIM_HandleTypeDef *right_front_timer,
                         TIM_HandleTypeDef *left_rear_timer,
                         TIM_HandleTypeDef *right_rear_timer);
void CprCalibration_Poll(void);
void CprCalibration_RequestLineToggle(void);
uint64_t CprCalibration_GetCprMilli(CprWheel wheel);
int64_t CprCalibration_GetTicks(CprWheel wheel);
uint8_t CprCalibration_GetEncoderCount(CprWheel wheel, uint16_t *count);

#endif /* CPR_CALIBRATION_H */
