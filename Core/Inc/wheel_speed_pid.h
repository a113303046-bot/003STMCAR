#ifndef WHEEL_SPEED_PID_H
#define WHEEL_SPEED_PID_H

#include "cpr_calibration.h"

uint8_t WheelSpeedPid_Init(float base_speed_rpm,
                           float base_pwm_percent,
                           const uint64_t cpr_milli[CPR_WHEEL_TOTAL],
                           const uint16_t initial_counts[CPR_WHEEL_TOTAL]);
void WheelSpeedPid_Reset(const uint16_t encoder_counts[CPR_WHEEL_TOTAL]);
void WheelSpeedPid_Stop(void);
uint8_t WheelSpeedPid_IsActive(void);
void WheelSpeedPid_Update(const uint16_t encoder_counts[CPR_WHEEL_TOTAL],
                          float left_duty_percent,
                          float right_duty_percent,
                          uint32_t control_interval_ms,
                          uint32_t output_duty_percent[CPR_WHEEL_TOTAL]);

#endif /* WHEEL_SPEED_PID_H */
