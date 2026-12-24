#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include "motor_pwm_sweep.h"

void LineFollower_Init(TIM_HandleTypeDef *pwm_timer,
                       const MotorPwmOutput outputs[CPR_WHEEL_TOTAL]);
void LineFollower_Start(void);
void LineFollower_Stop(void);
void LineFollower_PauseForObstacle(void);
void LineFollower_ResumeAfterObstacle(void);
/* Call from the periodic control timer interrupt at 5 ms intervals. */
void LineFollower_ControlTick(void);
uint8_t LineFollower_IsActive(void);
uint8_t LineFollower_IsSpeedPidActive(void);

#endif /* LINE_FOLLOWER_H */
