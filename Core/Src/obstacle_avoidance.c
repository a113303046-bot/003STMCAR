#include "main.h"
#include "obstacle_avoidance.h"
#include "line_follower.h"
#include "ultrasonic_sensor.h"

#include <stdint.h>
#include <string.h>

#define OBSTACLE_DISTANCE_CM 15U
#define OBSTACLE_SAMPLE_INTERVAL_MS 60U
#define OBSTACLE_STOP_HOLD_MS 150U
#define OBSTACLE_BYPASS_SPEED_PERCENT 45U

/* Tune these open-loop movement times for the robot's wheelbase and speed. */
#define OBSTACLE_BYPASS_TURN_MS 380U
#define OBSTACLE_BYPASS_SIDE_STEP_MS 650U
#define OBSTACLE_BYPASS_PASS_MS 900U

typedef enum
{
  OBSTACLE_STATE_IDLE = 0,
  OBSTACLE_STATE_STOPPED,
  OBSTACLE_STATE_TURN_OUT,
  OBSTACLE_STATE_MOVE_OUT,
  OBSTACLE_STATE_ALIGN_FORWARD,
  OBSTACLE_STATE_PASS,
  OBSTACLE_STATE_ALIGN_RETURN,
  OBSTACLE_STATE_MOVE_RETURN,
  OBSTACLE_STATE_REJOIN
} ObstacleAvoidanceState;

static TIM_HandleTypeDef *s_pwm_timer;
static MotorPwmOutput s_outputs[CPR_WHEEL_TOTAL];
static ObstacleAvoidanceState s_state;
static uint32_t s_state_start_tick;
static uint32_t s_last_measurement_tick;

static void ObstacleAvoidance_SetDuty(CprWheel wheel, uint32_t percent)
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
  __HAL_TIM_SET_COMPARE(s_pwm_timer, s_outputs[wheel].pwm_channel,
                        (uint32_t)pulse);
}

static void ObstacleAvoidance_SetDirection(CprWheel wheel, uint8_t forward)
{
  GPIO_PinState in1_state;
  GPIO_PinState in2_state;

  if ((wheel >= CPR_WHEEL_TOTAL) || (s_outputs[wheel].in1_port == NULL) ||
      (s_outputs[wheel].in2_port == NULL))
  {
    return;
  }

  in1_state = (forward != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
  in2_state = (forward != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;

  HAL_GPIO_WritePin(s_outputs[wheel].in1_port, s_outputs[wheel].in1_pin,
                    in1_state);
  HAL_GPIO_WritePin(s_outputs[wheel].in2_port, s_outputs[wheel].in2_pin,
                    in2_state);
}

static void ObstacleAvoidance_AllOff(void)
{
  uint32_t wheel;

  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    ObstacleAvoidance_SetDuty((CprWheel)wheel, 0U);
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

static void ObstacleAvoidance_DriveStraight(uint32_t percent)
{
  uint32_t wheel;

  ObstacleAvoidance_AllOff();
  for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
  {
    ObstacleAvoidance_SetDirection((CprWheel)wheel, 1U);
    ObstacleAvoidance_SetDuty((CprWheel)wheel, percent);
  }
}

static void ObstacleAvoidance_PivotLeft(void)
{
  ObstacleAvoidance_AllOff();
  ObstacleAvoidance_SetDirection(CPR_WHEEL_FL, 0U);
  ObstacleAvoidance_SetDirection(CPR_WHEEL_RL, 0U);
  ObstacleAvoidance_SetDirection(CPR_WHEEL_FR, 1U);
  ObstacleAvoidance_SetDirection(CPR_WHEEL_RR, 1U);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_FL, OBSTACLE_BYPASS_SPEED_PERCENT);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_RL, OBSTACLE_BYPASS_SPEED_PERCENT);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_FR, OBSTACLE_BYPASS_SPEED_PERCENT);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_RR, OBSTACLE_BYPASS_SPEED_PERCENT);
}

static void ObstacleAvoidance_PivotRight(void)
{
  ObstacleAvoidance_AllOff();
  ObstacleAvoidance_SetDirection(CPR_WHEEL_FL, 1U);
  ObstacleAvoidance_SetDirection(CPR_WHEEL_RL, 1U);
  ObstacleAvoidance_SetDirection(CPR_WHEEL_FR, 0U);
  ObstacleAvoidance_SetDirection(CPR_WHEEL_RR, 0U);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_FL, OBSTACLE_BYPASS_SPEED_PERCENT);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_RL, OBSTACLE_BYPASS_SPEED_PERCENT);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_FR, OBSTACLE_BYPASS_SPEED_PERCENT);
  ObstacleAvoidance_SetDuty(CPR_WHEEL_RR, OBSTACLE_BYPASS_SPEED_PERCENT);
}

static uint32_t ObstacleAvoidance_GetStateDurationMs(void)
{
  switch (s_state)
  {
    case OBSTACLE_STATE_STOPPED:
      return OBSTACLE_STOP_HOLD_MS;

    case OBSTACLE_STATE_TURN_OUT:
    case OBSTACLE_STATE_ALIGN_FORWARD:
    case OBSTACLE_STATE_ALIGN_RETURN:
    case OBSTACLE_STATE_REJOIN:
      return OBSTACLE_BYPASS_TURN_MS;

    case OBSTACLE_STATE_MOVE_OUT:
    case OBSTACLE_STATE_MOVE_RETURN:
      return OBSTACLE_BYPASS_SIDE_STEP_MS;

    case OBSTACLE_STATE_PASS:
      return OBSTACLE_BYPASS_PASS_MS;

    case OBSTACLE_STATE_IDLE:
    default:
      return 0U;
  }
}

static void ObstacleAvoidance_EnterState(ObstacleAvoidanceState next_state)
{
  s_state = next_state;
  s_state_start_tick = HAL_GetTick();

  switch (s_state)
  {
    case OBSTACLE_STATE_TURN_OUT:
    case OBSTACLE_STATE_REJOIN:
      ObstacleAvoidance_PivotLeft();
      break;

    case OBSTACLE_STATE_ALIGN_FORWARD:
    case OBSTACLE_STATE_ALIGN_RETURN:
      ObstacleAvoidance_PivotRight();
      break;

    case OBSTACLE_STATE_MOVE_OUT:
    case OBSTACLE_STATE_PASS:
    case OBSTACLE_STATE_MOVE_RETURN:
      ObstacleAvoidance_DriveStraight(OBSTACLE_BYPASS_SPEED_PERCENT);
      break;

    case OBSTACLE_STATE_IDLE:
    case OBSTACLE_STATE_STOPPED:
    default:
      ObstacleAvoidance_AllOff();
      break;
  }
}

void ObstacleAvoidance_Init(TIM_HandleTypeDef *pwm_timer,
                            const MotorPwmOutput outputs[CPR_WHEEL_TOTAL])
{
  uint32_t wheel;

  s_pwm_timer = pwm_timer;
  s_state = OBSTACLE_STATE_IDLE;
  s_state_start_tick = HAL_GetTick();
  s_last_measurement_tick = s_state_start_tick;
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
}

void ObstacleAvoidance_Stop(void)
{
  LineFollower_PauseForObstacle();
  ObstacleAvoidance_AllOff();
  ObstacleAvoidance_EnterState(OBSTACLE_STATE_STOPPED);
}

void ObstacleAvoidance_Bypass(void)
{
  if ((s_state != OBSTACLE_STATE_STOPPED) ||
      (LineFollower_IsActive() == 0U))
  {
    return;
  }

  ObstacleAvoidance_EnterState(OBSTACLE_STATE_TURN_OUT);
}

void ObstacleAvoidance_Poll(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t distance_cm;

  if (s_state == OBSTACLE_STATE_IDLE)
  {
    if ((LineFollower_IsActive() == 0U) ||
        ((now - s_last_measurement_tick) < OBSTACLE_SAMPLE_INTERVAL_MS))
    {
      return;
    }

    s_last_measurement_tick = now;
    if ((UltrasonicSensor_ReadDistanceCm(&distance_cm) != 0U) &&
        (distance_cm <= OBSTACLE_DISTANCE_CM))
    {
      ObstacleAvoidance_Stop();
    }
    return;
  }

  /* LINE OFF or the blue button cancels the maneuver without restarting. */
  if (LineFollower_IsActive() == 0U)
  {
    ObstacleAvoidance_AllOff();
    s_state = OBSTACLE_STATE_IDLE;
    return;
  }

  if ((s_state == OBSTACLE_STATE_STOPPED) &&
      ((now - s_state_start_tick) >= OBSTACLE_STOP_HOLD_MS))
  {
    ObstacleAvoidance_Bypass();
    return;
  }

  if ((s_state != OBSTACLE_STATE_STOPPED) &&
      ((now - s_state_start_tick) >= ObstacleAvoidance_GetStateDurationMs()))
  {
    switch (s_state)
    {
      case OBSTACLE_STATE_TURN_OUT:
        ObstacleAvoidance_EnterState(OBSTACLE_STATE_MOVE_OUT);
        break;

      case OBSTACLE_STATE_MOVE_OUT:
        ObstacleAvoidance_EnterState(OBSTACLE_STATE_ALIGN_FORWARD);
        break;

      case OBSTACLE_STATE_ALIGN_FORWARD:
        ObstacleAvoidance_EnterState(OBSTACLE_STATE_PASS);
        break;

      case OBSTACLE_STATE_PASS:
        ObstacleAvoidance_EnterState(OBSTACLE_STATE_ALIGN_RETURN);
        break;

      case OBSTACLE_STATE_ALIGN_RETURN:
        ObstacleAvoidance_EnterState(OBSTACLE_STATE_MOVE_RETURN);
        break;

      case OBSTACLE_STATE_MOVE_RETURN:
        ObstacleAvoidance_EnterState(OBSTACLE_STATE_REJOIN);
        break;

      case OBSTACLE_STATE_REJOIN:
        ObstacleAvoidance_AllOff();
        LineFollower_ResumeAfterObstacle();
        s_state = OBSTACLE_STATE_IDLE;
        s_last_measurement_tick = now;
        break;

      case OBSTACLE_STATE_IDLE:
      case OBSTACLE_STATE_STOPPED:
      default:
        break;
    }
  }
}

uint8_t ObstacleAvoidance_IsActive(void)
{
  return (s_state != OBSTACLE_STATE_IDLE) ? 1U : 0U;
}
