#include "main.h"
#include "line_follower.h"
#include "chassis_geometry.h"
#include "line_pid.h"
#include "wheel_speed_pid.h"

#include <stdint.h>
#include <string.h>

/* The sensor order is left to right: OUT1, OUT2, OUT3, OUT4, OUT5.
   Most TCRT5000 comparator boards pull their digital output low on black. */
#define LINE_SENSOR_BLACK_LEVEL GPIO_PIN_RESET
#define LINE_BASE_PWM_PERCENT 100U
#define LINE_BASE_SPEED_RPM 0.0f /* 0 uses the average RPM at LINE_BASE_PWM_PERCENT. */
#define LINE_LOST_SEARCH_PWM_PERCENT 50U
#define LINE_LOST_TURN_MS 900U
#define LINE_LOST_STOP_MS 200U
#define LINE_LOST_REVERSE_MS 250U
#define LINE_LOST_ALTERNATE_MS 1800U
#define LINE_CONTROL_INTERVAL_MS 5U

typedef enum
{
  LINE_SEARCH_IDLE = 0,
  LINE_SEARCH_INITIAL_TURN,
  LINE_SEARCH_PAUSE,
  LINE_SEARCH_REVERSE,
  LINE_SEARCH_ALTERNATING_TURN
} LineSearchState;

static GPIO_TypeDef *const s_sensor_ports[5] =
{
  TCRT_OUT1_GPIO_Port, TCRT_OUT2_GPIO_Port, TCRT_OUT3_GPIO_Port,
  TCRT_OUT4_GPIO_Port, TCRT_OUT5_GPIO_Port
};

static const uint16_t s_sensor_pins[5] =
{
  TCRT_OUT1_Pin, TCRT_OUT2_Pin, TCRT_OUT3_Pin,
  TCRT_OUT4_Pin, TCRT_OUT5_Pin
};

static const int16_t s_sensor_positions_mm[5] =
{
  -((int16_t)LINE_SENSOR_GAP_OUT1_OUT2_MM +
    (int16_t)LINE_SENSOR_GAP_OUT2_OUT3_MM),
  -(int16_t)LINE_SENSOR_GAP_OUT2_OUT3_MM,
  0,
  (int16_t)LINE_SENSOR_GAP_OUT3_OUT4_MM,
  (int16_t)(LINE_SENSOR_GAP_OUT3_OUT4_MM +
            LINE_SENSOR_GAP_OUT4_OUT5_MM)
};

static TIM_HandleTypeDef *s_pwm_timer;
static MotorPwmOutput s_outputs[CPR_WHEEL_TOTAL];
static volatile uint8_t s_active;
static volatile uint8_t s_paused_for_obstacle;
static int8_t s_last_turn;
static LineSearchState s_search_state;
static int8_t s_search_direction;
static uint32_t s_search_state_elapsed_ms;

static void LineFollower_SetDuty(CprWheel wheel, uint32_t percent)
{
  uint32_t auto_reload;
  uint64_t pulse;

  if ((s_pwm_timer == NULL) || (wheel >= CPR_WHEEL_TOTAL))
  {
    return;
  }

  auto_reload = __HAL_TIM_GET_AUTORELOAD(s_pwm_timer);
  pulse = (((uint64_t)auto_reload + 1ULL) * percent + 50ULL) / 100ULL;
  if (pulse > auto_reload)
  {
    pulse = auto_reload;
  }
  __HAL_TIM_SET_COMPARE(s_pwm_timer, s_outputs[wheel].pwm_channel, (uint32_t)pulse);
}

static void LineFollower_SetForward(CprWheel wheel)
{
  HAL_GPIO_WritePin(s_outputs[wheel].in1_port, s_outputs[wheel].in1_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(s_outputs[wheel].in2_port, s_outputs[wheel].in2_pin, GPIO_PIN_RESET);
}

static void LineFollower_SetReverse(CprWheel wheel)
{
  HAL_GPIO_WritePin(s_outputs[wheel].in1_port, s_outputs[wheel].in1_pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(s_outputs[wheel].in2_port, s_outputs[wheel].in2_pin, GPIO_PIN_SET);
}

static void LineFollower_AllOff(void)
{
  uint32_t wheel;

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    LineFollower_SetDuty((CprWheel)wheel, 0U);
    if (s_outputs[wheel].in1_port != NULL)
    {
      HAL_GPIO_WritePin(s_outputs[wheel].in1_port, s_outputs[wheel].in1_pin,
                        GPIO_PIN_RESET);
    }
    if (s_outputs[wheel].in2_port != NULL)
    {
      HAL_GPIO_WritePin(s_outputs[wheel].in2_port, s_outputs[wheel].in2_pin,
                        GPIO_PIN_RESET);
    }
  }
}

static void LineFollower_SetSideDuty(uint32_t left_percent, uint32_t right_percent)
{
  LineFollower_SetDuty(CPR_WHEEL_FL, left_percent);
  LineFollower_SetDuty(CPR_WHEEL_RL, left_percent);
  LineFollower_SetDuty(CPR_WHEEL_FR, right_percent);
  LineFollower_SetDuty(CPR_WHEEL_RR, right_percent);
}

static void LineFollower_SetAllForward(void)
{
  uint32_t wheel;

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    LineFollower_SetForward((CprWheel)wheel);
  }
}

static void LineFollower_SetAllReverse(void)
{
  uint32_t wheel;

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    LineFollower_SetReverse((CprWheel)wheel);
  }
}

static void LineFollower_DriveBackward(uint32_t percent)
{
  LineFollower_SetAllReverse();
  LineFollower_SetSideDuty(percent, percent);
}

static void LineFollower_SetPivotSearch(int8_t direction, uint32_t percent)
{
  if (direction > 0)
  {
    /* Positive error points right: left side forward, right side reverse. */
    LineFollower_SetForward(CPR_WHEEL_FL);
    LineFollower_SetForward(CPR_WHEEL_RL);
    LineFollower_SetReverse(CPR_WHEEL_FR);
    LineFollower_SetReverse(CPR_WHEEL_RR);
  }
  else
  {
    LineFollower_SetReverse(CPR_WHEEL_FL);
    LineFollower_SetReverse(CPR_WHEEL_RL);
    LineFollower_SetForward(CPR_WHEEL_FR);
    LineFollower_SetForward(CPR_WHEEL_RR);
  }

  LineFollower_SetSideDuty(percent, percent);
}

static uint8_t LineFollower_ConfigureSpeedPid(void)
{
  uint32_t wheel;
  float base_speed_rpm = LINE_BASE_SPEED_RPM;
  uint64_t cpr_milli[CPR_WHEEL_TOTAL];
  uint16_t encoder_counts[CPR_WHEEL_TOTAL];

  WheelSpeedPid_Stop();

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    cpr_milli[wheel] = CprCalibration_GetCprMilli((CprWheel)wheel);
    if ((cpr_milli[wheel] == 0ULL) ||
        (CprCalibration_GetEncoderCount((CprWheel)wheel,
                                        &encoder_counts[wheel]) == 0U))
    {
      return 0U;
    }
  }

  if (base_speed_rpm <= 0.0f)
  {
    float rpm_sum = 0.0f;

    for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
    {
      uint64_t rpm_centi;
      if (MotorPwmSweep_GetRpmAtPercent((CprWheel)wheel,
                                        LINE_BASE_PWM_PERCENT,
                                        &rpm_centi) == 0U)
      {
        return 0U;
      }
      rpm_sum += (float)rpm_centi / 100.0f;
    }
    base_speed_rpm = rpm_sum / (float)CPR_WHEEL_TOTAL;
  }

  if (base_speed_rpm <= 0.0f)
  {
    return 0U;
  }

  return WheelSpeedPid_Init(base_speed_rpm,
                            (float)LINE_BASE_PWM_PERCENT,
                            cpr_milli,
                            encoder_counts);
}

static void LineFollower_ResetSpeedPid(void)
{
  uint32_t wheel;
  uint16_t encoder_counts[CPR_WHEEL_TOTAL];

  if (WheelSpeedPid_IsActive() == 0U)
  {
    return;
  }

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    if (CprCalibration_GetEncoderCount((CprWheel)wheel,
                                       &encoder_counts[wheel]) == 0U)
    {
      return;
    }
  }
  WheelSpeedPid_Reset(encoder_counts);
}

static uint32_t LineFollower_DutyToUint(float percent)
{
  if (percent <= 0.0f)
  {
    return 0U;
  }
  if (percent >= 100.0f)
  {
    return 100U;
  }
  return (uint32_t)(percent + 0.5f);
}

static void LineFollower_ApplySpeedPid(float left_duty_percent,
                                       float right_duty_percent)
{
  uint32_t wheel;
  uint16_t encoder_counts[CPR_WHEEL_TOTAL];
  uint32_t output_duty[CPR_WHEEL_TOTAL];

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    if (CprCalibration_GetEncoderCount((CprWheel)wheel,
                                       &encoder_counts[wheel]) == 0U)
    {
      LineFollower_SetSideDuty(LineFollower_DutyToUint(left_duty_percent),
                               LineFollower_DutyToUint(right_duty_percent));
      return;
    }
  }

  WheelSpeedPid_Update(encoder_counts,
                       left_duty_percent,
                       right_duty_percent,
                       LINE_CONTROL_INTERVAL_MS,
                       output_duty);
  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    LineFollower_SetDuty((CprWheel)wheel, output_duty[wheel]);
  }
}

static void LineFollower_UpdateLostSearch(void)
{
  if (s_search_state == LINE_SEARCH_IDLE)
  {
    LineFollower_ResetSpeedPid();
    LineFollower_SetSideDuty(0U, 0U);
    s_search_state = LINE_SEARCH_INITIAL_TURN;
    s_search_direction = s_last_turn;
    s_search_state_elapsed_ms = 0U;
  }
  else
  {
    s_search_state_elapsed_ms += LINE_CONTROL_INTERVAL_MS;
  }

  switch (s_search_state)
  {
    case LINE_SEARCH_INITIAL_TURN:
      if (s_search_state_elapsed_ms >= LINE_LOST_TURN_MS)
      {
        s_search_state = LINE_SEARCH_PAUSE;
        s_search_state_elapsed_ms = 0U;
        LineFollower_AllOff();
      }
      else
      {
        LineFollower_SetPivotSearch(s_search_direction, LINE_LOST_SEARCH_PWM_PERCENT);
      }
      break;

    case LINE_SEARCH_PAUSE:
      if (s_search_state_elapsed_ms >= LINE_LOST_STOP_MS)
      {
        s_search_state = LINE_SEARCH_REVERSE;
        s_search_state_elapsed_ms = 0U;
        LineFollower_DriveBackward(LINE_LOST_SEARCH_PWM_PERCENT);
      }
      else
      {
        LineFollower_AllOff();
      }
      break;

    case LINE_SEARCH_REVERSE:
      if (s_search_state_elapsed_ms >= LINE_LOST_REVERSE_MS)
      {
        LineFollower_SetSideDuty(0U, 0U);
        s_search_state = LINE_SEARCH_ALTERNATING_TURN;
        s_search_state_elapsed_ms = 0U;
        LineFollower_SetPivotSearch(s_search_direction,
                                    LINE_LOST_SEARCH_PWM_PERCENT);
      }
      else
      {
        LineFollower_DriveBackward(LINE_LOST_SEARCH_PWM_PERCENT);
      }
      break;

    case LINE_SEARCH_ALTERNATING_TURN:
      if (s_search_state_elapsed_ms >= LINE_LOST_ALTERNATE_MS)
      {
        LineFollower_SetSideDuty(0U, 0U);
        s_search_direction = (int8_t)-s_search_direction;
        s_search_state_elapsed_ms = 0U;
      }
      LineFollower_SetPivotSearch(s_search_direction,
                                  LINE_LOST_SEARCH_PWM_PERCENT);
      break;

    case LINE_SEARCH_IDLE:
    default:
      break;
  }
}

void LineFollower_Init(TIM_HandleTypeDef *pwm_timer,
                       const MotorPwmOutput outputs[CPR_WHEEL_TOTAL])
{
  uint32_t wheel;

  s_pwm_timer = pwm_timer;
  s_active = 0U;
  s_paused_for_obstacle = 0U;
  s_last_turn = 1;
  s_search_state = LINE_SEARCH_IDLE;
  s_search_direction = 1;
  s_search_state_elapsed_ms = 0U;
  LinePid_Init((float)LINE_BASE_PWM_PERCENT);
  WheelSpeedPid_Stop();

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    if (outputs != NULL)
    {
      s_outputs[wheel] = outputs[wheel];
    }
    else
    {
      (void)memset(&s_outputs[wheel], 0, sizeof(s_outputs[wheel]));
    }
  }

  LineFollower_AllOff();
}

void LineFollower_Start(void)
{
  s_active = 0U;
  s_paused_for_obstacle = 0U;
  WheelSpeedPid_Stop();
  if (s_pwm_timer == NULL)
  {
    return;
  }

  LineFollower_AllOff();
  LineFollower_SetAllForward();

  s_last_turn = 1;
  s_search_state = LINE_SEARCH_IDLE;
  s_search_direction = s_last_turn;
  s_search_state_elapsed_ms = 0U;
  LinePid_Reset();
  (void)LineFollower_ConfigureSpeedPid();
  s_active = 1U;
}

void LineFollower_Stop(void)
{
  s_active = 0U;
  s_paused_for_obstacle = 0U;
  s_search_state = LINE_SEARCH_IDLE;
  s_search_state_elapsed_ms = 0U;
  LinePid_Reset();
  WheelSpeedPid_Stop();
  LineFollower_AllOff();
}

void LineFollower_PauseForObstacle(void)
{
  if (s_active != 0U)
  {
    s_paused_for_obstacle = 1U;
  }
}

void LineFollower_ResumeAfterObstacle(void)
{
  if ((s_active == 0U) || (s_paused_for_obstacle == 0U))
  {
    return;
  }

  LineFollower_ResetSpeedPid();
  LinePid_Reset();
  s_search_state = LINE_SEARCH_IDLE;
  s_search_direction = s_last_turn;
  s_search_state_elapsed_ms = 0U;
  LineFollower_SetAllForward();
  s_paused_for_obstacle = 0U;
}

uint8_t LineFollower_IsActive(void)
{
  return s_active;
}

uint8_t LineFollower_IsSpeedPidActive(void)
{
  return WheelSpeedPid_IsActive();
}

void LineFollower_ControlTick(void)
{
  uint32_t black_count = 0U;
  int32_t weighted_position = 0;
  uint32_t sensor;
  float correction;
  float left_percent;
  float right_percent;

  if ((s_active == 0U) || (s_paused_for_obstacle != 0U))
  {
    return;
  }

  for (sensor = 0U; sensor < 5U; ++sensor)
  {
    if (HAL_GPIO_ReadPin(s_sensor_ports[sensor], s_sensor_pins[sensor]) ==
        LINE_SENSOR_BLACK_LEVEL)
    {
      ++black_count;
      weighted_position += s_sensor_positions_mm[sensor];
    }
  }

  if (black_count == 0U)
  {
    LinePid_Reset();
    LineFollower_UpdateLostSearch();
    return;
  }

  if (s_search_state != LINE_SEARCH_IDLE)
  {
    /* Restore forward wheel direction as soon as any sensor sees the line. */
    LineFollower_ResetSpeedPid();
    LineFollower_SetSideDuty(0U, 0U);
    s_search_state = LINE_SEARCH_IDLE;
    s_search_state_elapsed_ms = 0U;
    LinePid_Reset();
    LineFollower_SetAllForward();
  }

  /* Positive error means the line is to the right of the sensor center. */
  if (weighted_position > 0)
  {
    s_last_turn = 1;
  }
  else if (weighted_position < 0)
  {
    s_last_turn = -1;
  }

  correction = LinePid_Update(weighted_position,
                              black_count,
                              LINE_CONTROL_INTERVAL_MS);
  left_percent = (float)LINE_BASE_PWM_PERCENT + correction;
  right_percent = (float)LINE_BASE_PWM_PERCENT - correction;

  if (WheelSpeedPid_IsActive() != 0U)
  {
    LineFollower_ApplySpeedPid(left_percent, right_percent);
  }
  else
  {
    LineFollower_SetSideDuty(LineFollower_DutyToUint(left_percent),
                             LineFollower_DutyToUint(right_percent));
  }
}
