#include "line_pid.h"

#include "chassis_geometry.h"
#include "pid_controller.h"

#define LINE_PID_REFERENCE_PWM_PERCENT 42.0f
#define LINE_PID_REFERENCE_KP 12.0f
#define LINE_PID_REFERENCE_KI 0.2f
#define LINE_PID_REFERENCE_KD 0.01f
#define LINE_PID_REFERENCE_MAX_CORRECTION_PERCENT 24.0f

static PIDController s_controller;

void LinePid_Init(float base_pwm_percent)
{
  float gain_scale;
  float max_correction_percent;

  if (base_pwm_percent <= 0.0f)
  {
    base_pwm_percent = LINE_PID_REFERENCE_PWM_PERCENT;
  }

  /* Scale the original 42% tune with the requested forward speed. */
  gain_scale = base_pwm_percent / LINE_PID_REFERENCE_PWM_PERCENT;
  max_correction_percent = LINE_PID_REFERENCE_MAX_CORRECTION_PERCENT *
                           gain_scale;

  PIDController_Init(&s_controller,
                     LINE_PID_REFERENCE_KP * gain_scale,
                     LINE_PID_REFERENCE_KI * gain_scale,
                     LINE_PID_REFERENCE_KD * gain_scale,
                     -max_correction_percent,
                     max_correction_percent);
}

void LinePid_Reset(void)
{
  PIDController_Reset(&s_controller);
}

float LinePid_Update(int32_t weighted_position,
                     uint32_t black_sensor_count,
                     uint32_t elapsed_ms)
{
  float line_position;

  if ((black_sensor_count == 0U) || (black_sensor_count >= 5U) ||
      (elapsed_ms == 0U))
  {
    LinePid_Reset();
    return 0.0f;
  }

  /* Positive position means right of center; scale millimeters to average
     sensor-gap units so the existing PID gains keep their original scale. */
  line_position = (float)weighted_position / (float)black_sensor_count /
                  (float)LINE_SENSOR_REFERENCE_SPACING_MM;
  return PIDController_Update(&s_controller,
                              line_position,
                              (float)elapsed_ms / 1000.0f);
}
