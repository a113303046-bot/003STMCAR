#include "pid_controller.h"

#include <stddef.h>

static float PIDController_Clamp(float value, float minimum, float maximum)
{
  if (value < minimum)
  {
    return minimum;
  }
  if (value > maximum)
  {
    return maximum;
  }
  return value;
}

void PIDController_Init(PIDController *controller,
                        float kp,
                        float ki,
                        float kd,
                        float output_min,
                        float output_max)
{
  if (controller == NULL)
  {
    return;
  }

  controller->kp = kp;
  controller->ki = ki;
  controller->kd = kd;
  controller->output_min = output_min;
  controller->output_max = output_max;
  PIDController_Reset(controller);
}

void PIDController_Reset(PIDController *controller)
{
  if (controller == NULL)
  {
    return;
  }

  controller->integral = 0.0f;
  controller->previous_error = 0.0f;
  controller->has_previous_error = 0U;
}

float PIDController_Update(PIDController *controller,
                           float error,
                           float elapsed_seconds)
{
  float derivative;
  float candidate_integral;
  float unclamped_output;

  if ((controller == NULL) || (elapsed_seconds <= 0.0f))
  {
    return 0.0f;
  }

  derivative = 0.0f;
  if (controller->has_previous_error != 0U)
  {
    derivative = (error - controller->previous_error) / elapsed_seconds;
  }

  candidate_integral = controller->integral + error * elapsed_seconds;
  unclamped_output = (controller->kp * error) +
                     (controller->ki * candidate_integral) +
                     (controller->kd * derivative);

  /* Conditional integration prevents the integral from winding up at a limit. */
  if (((unclamped_output <= controller->output_max) &&
       (unclamped_output >= controller->output_min)) ||
      ((unclamped_output > controller->output_max) && (error < 0.0f)) ||
      ((unclamped_output < controller->output_min) && (error > 0.0f)))
  {
    controller->integral = candidate_integral;
  }

  controller->previous_error = error;
  controller->has_previous_error = 1U;

  unclamped_output = (controller->kp * error) +
                     (controller->ki * controller->integral) +
                     (controller->kd * derivative);
  return PIDController_Clamp(unclamped_output,
                            controller->output_min,
                            controller->output_max);
}
