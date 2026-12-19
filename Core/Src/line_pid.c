#include "line_pid.h"

#include "chassis_geometry.h"
#include "pid_controller.h"

#define LINE_PID_KP 12.0f
#define LINE_PID_KI 0.2f
#define LINE_PID_KD 0.01f
#define LINE_PID_MAX_CORRECTION_PERCENT 24.0f

static PIDController s_controller;

void LinePid_Init(void)
{
  PIDController_Init(&s_controller,
                     LINE_PID_KP,
                     LINE_PID_KI,
                     LINE_PID_KD,
                     -LINE_PID_MAX_CORRECTION_PERCENT,
                     LINE_PID_MAX_CORRECTION_PERCENT);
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
