
#include "wheel_speed_pid.h"

#include "pid_controller.h"
#include "rpm_calculation.h"

#include <stddef.h>

/* About 2x the 42% tune for the flatter RPM-per-PWM slope near 100%. */
#define WHEEL_SPEED_PID_KP 0.30f
#define WHEEL_SPEED_PID_KI 0.40f
#define WHEEL_SPEED_PID_KD 0.002f
#define WHEEL_SPEED_PID_MAX_PWM_CORRECTION 30.0f
#define WHEEL_SPEED_PID_SAMPLE_MS 50U

static PIDController s_controllers[CPR_WHEEL_TOTAL];
static uint64_t s_cpr_milli[CPR_WHEEL_TOTAL];
static uint16_t s_last_encoder_counts[CPR_WHEEL_TOTAL];
static float s_pwm_corrections[CPR_WHEEL_TOTAL];
static float s_base_speed_rpm;
static float s_base_pwm_percent;
static uint32_t s_elapsed_since_update_ms;
static volatile uint8_t s_active;

static int64_t WheelSpeedPid_GetTickDelta(uint16_t current, uint16_t previous)
{
  uint16_t wrapped_delta = (uint16_t)(current - previous);

  if (wrapped_delta <= 32767U)
  {
    return (int64_t)wrapped_delta;
  }
  return (int64_t)wrapped_delta - 65536LL;
}

static uint32_t WheelSpeedPid_ClampDuty(float duty_percent)
{
  if (duty_percent <= 0.0f)
  {
    return 0U;
  }
  if (duty_percent >= 100.0f)
  {
    return 100U;
  }
  return (uint32_t)(duty_percent + 0.5f);
}

uint8_t WheelSpeedPid_Init(float base_speed_rpm,
                           float base_pwm_percent,
                           const uint64_t cpr_milli[CPR_WHEEL_TOTAL],
                           const uint16_t initial_counts[CPR_WHEEL_TOTAL])
{
  uint32_t wheel;

  s_active = 0U;
  if ((base_speed_rpm <= 0.0f) || (base_pwm_percent <= 0.0f) ||
      (base_pwm_percent > 100.0f) || (cpr_milli == NULL) ||
      (initial_counts == NULL))
  {
    return 0U;
  }

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    if (cpr_milli[wheel] == 0ULL)
    {
      return 0U;
    }

    s_cpr_milli[wheel] = cpr_milli[wheel];
    s_last_encoder_counts[wheel] = initial_counts[wheel];
    s_pwm_corrections[wheel] = 0.0f;
    PIDController_Init(&s_controllers[wheel],
                       WHEEL_SPEED_PID_KP,
                       WHEEL_SPEED_PID_KI,
                       WHEEL_SPEED_PID_KD,
                       -WHEEL_SPEED_PID_MAX_PWM_CORRECTION,
                       WHEEL_SPEED_PID_MAX_PWM_CORRECTION);
  }

  s_base_speed_rpm = base_speed_rpm;
  s_base_pwm_percent = base_pwm_percent;
  s_elapsed_since_update_ms = 0U;
  s_active = 1U;
  return 1U;
}

void WheelSpeedPid_Reset(const uint16_t encoder_counts[CPR_WHEEL_TOTAL])
{
  uint32_t wheel;

  if ((s_active == 0U) || (encoder_counts == NULL))
  {
    return;
  }

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    PIDController_Reset(&s_controllers[wheel]);
    s_last_encoder_counts[wheel] = encoder_counts[wheel];
    s_pwm_corrections[wheel] = 0.0f;
  }
  s_elapsed_since_update_ms = 0U;
}

void WheelSpeedPid_Stop(void)
{
  s_active = 0U;
  s_elapsed_since_update_ms = 0U;
  s_base_speed_rpm = 0.0f;
  s_base_pwm_percent = 0.0f;
}

uint8_t WheelSpeedPid_IsActive(void)
{
  return s_active;
}

void WheelSpeedPid_Update(const uint16_t encoder_counts[CPR_WHEEL_TOTAL],
                          float left_duty_percent,
                          float right_duty_percent,
                          uint32_t control_interval_ms,
                          uint32_t output_duty_percent[CPR_WHEEL_TOTAL])
{
  uint32_t wheel;

  if ((s_active == 0U) || (encoder_counts == NULL) ||
      (output_duty_percent == NULL) || (control_interval_ms == 0U))
  {
    return;
  }

  s_elapsed_since_update_ms += control_interval_ms;
  if (s_elapsed_since_update_ms >= WHEEL_SPEED_PID_SAMPLE_MS)
  {
    uint32_t elapsed_ms = s_elapsed_since_update_ms;
    float elapsed_seconds = (float)elapsed_ms / 1000.0f;

    for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
    {
      int64_t delta_ticks = WheelSpeedPid_GetTickDelta(
          encoder_counts[wheel], s_last_encoder_counts[wheel]);
      uint64_t rpm_centi = RpmCalculation_Centi(delta_ticks,
                                                s_cpr_milli[wheel],
                                                elapsed_ms);
      float measured_rpm = (float)rpm_centi / 100.0f;
      float requested_duty = ((wheel == CPR_WHEEL_FL) ||
                              (wheel == CPR_WHEEL_RL)) ?
                             left_duty_percent : right_duty_percent;
      float target_rpm;

      if (requested_duty < 0.0f)
      {
        requested_duty = 0.0f;
      }
      else if (requested_duty > 100.0f)
      {
        requested_duty = 100.0f;
      }
      target_rpm = s_base_speed_rpm *
                   (requested_duty / s_base_pwm_percent);

      s_pwm_corrections[wheel] = PIDController_Update(&s_controllers[wheel],
                                                       target_rpm - measured_rpm,
                                                       elapsed_seconds);
      s_last_encoder_counts[wheel] = encoder_counts[wheel];
    }
    s_elapsed_since_update_ms = 0U;
  }

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    float requested_duty = ((wheel == CPR_WHEEL_FL) ||
                            (wheel == CPR_WHEEL_RL)) ?
                           left_duty_percent : right_duty_percent;
    output_duty_percent[wheel] = WheelSpeedPid_ClampDuty(
        requested_duty + s_pwm_corrections[wheel]);
  }
}
