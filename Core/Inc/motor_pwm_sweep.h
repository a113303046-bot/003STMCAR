#ifndef MOTOR_PWM_SWEEP_H
#define MOTOR_PWM_SWEEP_H

#include "cpr_calibration.h"

typedef struct
{
  uint32_t pwm_channel;
  GPIO_TypeDef *in1_port;
  uint16_t in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t in2_pin;
} MotorPwmOutput;

void MotorPwmSweep_Init(UART_HandleTypeDef *uart,
                        TIM_HandleTypeDef *pwm_timer,
                        const MotorPwmOutput outputs[CPR_WHEEL_TOTAL]);
void MotorPwmSweep_Start(CprWheel wheel);
void MotorPwmSweep_Poll(void);
void MotorPwmSweep_Abort(void);
uint8_t MotorPwmSweep_IsActive(void);
void MotorPwmSweep_PrintMatrix(void);
uint8_t MotorPwmSweep_GetRpmAtPercent(CprWheel wheel,
                                      uint32_t pwm_percent,
                                      uint64_t *rpm_centi);

#endif /* MOTOR_PWM_SWEEP_H */
