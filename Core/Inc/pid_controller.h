#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdint.h>

typedef struct
{
  float kp;
  float ki;
  float kd;
  float output_min;
  float output_max;
  float integral;
  float previous_error;
  uint8_t has_previous_error;
} PIDController;

void PIDController_Init(PIDController *controller,
                        float kp,
                        float ki,
                        float kd,
                        float output_min,
                        float output_max);
void PIDController_Reset(PIDController *controller);
float PIDController_Update(PIDController *controller,
                           float error,
                           float elapsed_seconds);

#endif /* PID_CONTROLLER_H */
