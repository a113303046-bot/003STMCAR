#ifndef OBSTACLE_AVOIDANCE_H
#define OBSTACLE_AVOIDANCE_H

#include "motor_pwm_sweep.h"

void ObstacleAvoidance_Init(TIM_HandleTypeDef *pwm_timer,
                            const MotorPwmOutput outputs[CPR_WHEEL_TOTAL]);
/* Stop line following and all wheel outputs while an obstacle is handled. */
void ObstacleAvoidance_Stop(void);
/* Start the non-blocking, timed path around the detected obstacle. */
void ObstacleAvoidance_Bypass(void);
/* Call frequently from the main loop to measure distance and advance the path. */
void ObstacleAvoidance_Poll(void);
uint8_t ObstacleAvoidance_IsActive(void);

#endif /* OBSTACLE_AVOIDANCE_H */
