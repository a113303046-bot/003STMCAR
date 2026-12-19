#include "motor_pwm_sweep.h"
#include "rpm_calculation.h"
#include "u64_format.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOTOR_PWM_STEP_PERCENT 5U
#define MOTOR_PWM_START_PERCENT 25U
#define MOTOR_PWM_MAX_PERCENT 100U
#define MOTOR_PWM_STEP_COUNT (MOTOR_PWM_MAX_PERCENT / MOTOR_PWM_STEP_PERCENT)
#define MOTOR_PWM_START_ROW ((MOTOR_PWM_START_PERCENT / MOTOR_PWM_STEP_PERCENT) - 1U)
#define MOTOR_PWM_SETTLE_MS 1000U
#define MOTOR_PWM_SAMPLE_MS 1000U

typedef enum
{
  MOTOR_SWEEP_IDLE = 0,
  MOTOR_SWEEP_SETTLING,
  MOTOR_SWEEP_SAMPLING
} MotorSweepState;

static UART_HandleTypeDef *s_uart;
static TIM_HandleTypeDef *s_pwm_timer;
static MotorPwmOutput s_outputs[CPR_WHEEL_TOTAL];
static uint64_t s_rpm_matrix_centi[MOTOR_PWM_STEP_COUNT][CPR_WHEEL_TOTAL];
static uint8_t s_rpm_valid[MOTOR_PWM_STEP_COUNT][CPR_WHEEL_TOTAL];
static MotorSweepState s_state;
static CprWheel s_active_wheel;
static uint32_t s_pwm_percent;
static uint32_t s_stage_start_tick;
static uint32_t s_sample_start_tick;
static int64_t s_sample_start_ticks;

static const char *s_wheel_names[CPR_WHEEL_TOTAL] = {"FL", "FR", "RL", "RR"};
static const uint64_t s_initial_fl_rpm_centi[MOTOR_PWM_STEP_COUNT] = {
  0ULL, 0ULL, 0ULL, 0ULL,
  4208ULL, 7042ULL, 9438ULL, 11698ULL, 13615ULL,
  15385ULL, 16813ULL, 18010ULL, 18990ULL, 19958ULL,
  20719ULL, 21292ULL, 22198ULL, 22490ULL, 23208ULL,
  25260ULL
};
static const uint64_t s_initial_fr_rpm_centi[
    MOTOR_PWM_STEP_COUNT - MOTOR_PWM_START_ROW] = {
  0ULL, 0ULL, 6396ULL, 8458ULL, 10313ULL, 11958ULL,
  13594ULL, 15083ULL, 16375ULL, 17552ULL, 18510ULL, 19333ULL,
  20510ULL, 20917ULL, 21958ULL, 24177ULL
};
static const uint64_t s_initial_rl_rpm_centi[
    MOTOR_PWM_STEP_COUNT - MOTOR_PWM_START_ROW] = {
  0ULL, 0ULL, 6802ULL, 9167ULL, 10865ULL, 12708ULL,
  14208ULL, 15563ULL, 16688ULL, 17802ULL, 18760ULL, 19500ULL,
  20646ULL, 20917ULL, 21833ULL, 24177ULL
};
static const uint64_t s_initial_rr_rpm_centi[
    MOTOR_PWM_STEP_COUNT - MOTOR_PWM_START_ROW] = {
  0ULL, 0ULL, 0ULL, 0ULL, 13063ULL,
  15375ULL, 16823ULL, 18052ULL, 19052ULL, 20042ULL, 20802ULL,
  21385ULL, 22313ULL, 22542ULL, 23271ULL, 25042ULL
};

static void MotorSweep_Send(const char *text)
{
  uint16_t length;

  if ((s_uart == NULL) || (text == NULL))
  {
    return;
  }

  length = (uint16_t)strlen(text);
  if (length > 0U)
  {
    (void)HAL_UART_Transmit(s_uart, (uint8_t *)text, length, 100U);
  }
}

static void MotorSweep_SetDuty(CprWheel wheel, uint32_t percent)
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

static void MotorSweep_AllOff(void)
{
  uint32_t i;

  for (i = 0U; i < CPR_WHEEL_TOTAL; ++i)
  {
    if (s_pwm_timer != NULL)
    {
      __HAL_TIM_SET_COMPARE(s_pwm_timer, s_outputs[i].pwm_channel, 0U);
    }
    if (s_outputs[i].in1_port != NULL)
    {
      HAL_GPIO_WritePin(s_outputs[i].in1_port, s_outputs[i].in1_pin, GPIO_PIN_RESET);
    }
    if (s_outputs[i].in2_port != NULL)
    {
      HAL_GPIO_WritePin(s_outputs[i].in2_port, s_outputs[i].in2_pin, GPIO_PIN_RESET);
    }
  }
}

static void MotorSweep_SetForward(CprWheel wheel)
{
  HAL_GPIO_WritePin(s_outputs[wheel].in1_port, s_outputs[wheel].in1_pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(s_outputs[wheel].in2_port, s_outputs[wheel].in2_pin, GPIO_PIN_RESET);
}

void MotorPwmSweep_Init(UART_HandleTypeDef *uart,
                        TIM_HandleTypeDef *pwm_timer,
                        const MotorPwmOutput outputs[CPR_WHEEL_TOTAL])
{
  uint32_t i;

  s_uart = uart;
  s_pwm_timer = pwm_timer;
  s_state = MOTOR_SWEEP_IDLE;
  s_pwm_percent = 0U;
  (void)memset(s_rpm_matrix_centi, 0, sizeof(s_rpm_matrix_centi));
  (void)memset(s_rpm_valid, 0, sizeof(s_rpm_valid));
  for (i = 0U; i < MOTOR_PWM_STEP_COUNT; ++i)
  {
    s_rpm_matrix_centi[i][CPR_WHEEL_FL] = s_initial_fl_rpm_centi[i];
    s_rpm_valid[i][CPR_WHEEL_FL] = 1U;
  }
  for (i = 0U; i < (MOTOR_PWM_STEP_COUNT - MOTOR_PWM_START_ROW); ++i)
  {
    uint32_t row = MOTOR_PWM_START_ROW + i;

    s_rpm_matrix_centi[row][CPR_WHEEL_FR] = s_initial_fr_rpm_centi[i];
    s_rpm_valid[row][CPR_WHEEL_FR] = 1U;
    s_rpm_matrix_centi[row][CPR_WHEEL_RL] = s_initial_rl_rpm_centi[i];
    s_rpm_valid[row][CPR_WHEEL_RL] = 1U;
    s_rpm_matrix_centi[row][CPR_WHEEL_RR] = s_initial_rr_rpm_centi[i];
    s_rpm_valid[row][CPR_WHEEL_RR] = 1U;
  }

  for (i = 0U; i < CPR_WHEEL_TOTAL; ++i)
  {
    if (outputs != NULL)
    {
      s_outputs[i] = outputs[i];
    }
    else
    {
      (void)memset(&s_outputs[i], 0, sizeof(s_outputs[i]));
    }
  }

  MotorSweep_AllOff();
}

void MotorPwmSweep_Start(CprWheel wheel)
{
  uint32_t step;

  if (s_state != MOTOR_SWEEP_IDLE)
  {
    MotorSweep_Send("A PWM sweep is already running. Use ABORT to stop it.\r\n");
    return;
  }
  if ((s_pwm_timer == NULL) || (wheel >= CPR_WHEEL_TOTAL) ||
      (CprCalibration_GetCprMilli(wheel) == 0ULL))
  {
    MotorSweep_Send("Calibrate this wheel's CPR before starting its sweep.\r\n");
    return;
  }

  MotorSweep_AllOff();
  for (step = MOTOR_PWM_START_ROW; step < MOTOR_PWM_STEP_COUNT; ++step)
  {
    s_rpm_matrix_centi[step][wheel] = 0ULL;
    s_rpm_valid[step][wheel] = 0U;
  }

  s_active_wheel = wheel;
  s_pwm_percent = MOTOR_PWM_START_PERCENT;
  s_stage_start_tick = HAL_GetTick();
  s_state = MOTOR_SWEEP_SETTLING;
  MotorSweep_SetForward(wheel);
  MotorSweep_SetDuty(wheel, s_pwm_percent);

  {
    char message[96];
    (void)snprintf(message, sizeof(message),
                   "SWEEP_BEGIN,%s,25-to-100-percent,settle=%u-ms,sample=%u-ms\r\n",
                   s_wheel_names[wheel], MOTOR_PWM_SETTLE_MS, MOTOR_PWM_SAMPLE_MS);
    MotorSweep_Send(message);
  }
}

void MotorPwmSweep_Abort(void)
{
  if (s_state == MOTOR_SWEEP_IDLE)
  {
    MotorSweep_Send("No active PWM sweep.\r\n");
    return;
  }

  MotorSweep_AllOff();
  s_state = MOTOR_SWEEP_IDLE;
  {
    char message[48];
    (void)snprintf(message, sizeof(message), "SWEEP_ABORTED,%s\r\n",
                   s_wheel_names[s_active_wheel]);
    MotorSweep_Send(message);
  }
}

uint8_t MotorPwmSweep_IsActive(void)
{
  return (s_state != MOTOR_SWEEP_IDLE) ? 1U : 0U;
}

uint8_t MotorPwmSweep_GetRpmAtPercent(CprWheel wheel,
                                      uint32_t pwm_percent,
                                      uint64_t *rpm_centi)
{
  uint32_t lower_percent;
  uint32_t upper_percent;
  uint32_t lower_row;
  uint32_t upper_row;
  uint64_t lower_rpm;
  uint64_t upper_rpm;
  uint64_t difference;
  uint32_t offset;

  if ((wheel >= CPR_WHEEL_TOTAL) || (rpm_centi == NULL) ||
      (pwm_percent < MOTOR_PWM_STEP_PERCENT) ||
      (pwm_percent > MOTOR_PWM_MAX_PERCENT))
  {
    return 0U;
  }

  lower_percent = (pwm_percent / MOTOR_PWM_STEP_PERCENT) *
                  MOTOR_PWM_STEP_PERCENT;
  lower_row = (lower_percent / MOTOR_PWM_STEP_PERCENT) - 1U;
  if ((pwm_percent % MOTOR_PWM_STEP_PERCENT) == 0U)
  {
    if (s_rpm_valid[lower_row][wheel] == 0U)
    {
      return 0U;
    }
    *rpm_centi = s_rpm_matrix_centi[lower_row][wheel];
    return 1U;
  }

  upper_percent = lower_percent + MOTOR_PWM_STEP_PERCENT;
  upper_row = (upper_percent / MOTOR_PWM_STEP_PERCENT) - 1U;
  if ((s_rpm_valid[lower_row][wheel] == 0U) ||
      (s_rpm_valid[upper_row][wheel] == 0U))
  {
    return 0U;
  }

  lower_rpm = s_rpm_matrix_centi[lower_row][wheel];
  upper_rpm = s_rpm_matrix_centi[upper_row][wheel];
  offset = pwm_percent - lower_percent;
  if (upper_rpm >= lower_rpm)
  {
    difference = upper_rpm - lower_rpm;
    *rpm_centi = lower_rpm + ((difference * offset) /
                              MOTOR_PWM_STEP_PERCENT);
  }
  else
  {
    difference = lower_rpm - upper_rpm;
    *rpm_centi = lower_rpm - ((difference * offset) /
                              MOTOR_PWM_STEP_PERCENT);
  }
  return 1U;
}

static void MotorSweep_RecordSample(uint32_t elapsed_ms)
{
  uint32_t step;
  int64_t delta_ticks;
  uint64_t cpr_milli;
  uint64_t rpm_centi;
  char message[96];
  char rpm_whole[U64_FORMAT_BUFFER_SIZE];

  step = (s_pwm_percent / MOTOR_PWM_STEP_PERCENT) - 1U;
  delta_ticks = CprCalibration_GetTicks(s_active_wheel) - s_sample_start_ticks;
  cpr_milli = CprCalibration_GetCprMilli(s_active_wheel);
  rpm_centi = RpmCalculation_Centi(delta_ticks, cpr_milli, elapsed_ms);
  s_rpm_matrix_centi[step][s_active_wheel] = rpm_centi;
  s_rpm_valid[step][s_active_wheel] = 1U;
  U64FormatDecimal(rpm_centi / 100ULL, rpm_whole, sizeof(rpm_whole));

  (void)snprintf(message, sizeof(message), "DATA,%s,%lu,%s.%02lu\r\n",
                 s_wheel_names[s_active_wheel], (unsigned long)s_pwm_percent,
                 rpm_whole, (unsigned long)(rpm_centi % 100ULL));
  MotorSweep_Send(message);
}

void MotorPwmSweep_Poll(void)
{
  uint32_t now;
  uint32_t elapsed_ms;

  if (s_state == MOTOR_SWEEP_IDLE)
  {
    return;
  }

  now = HAL_GetTick();
  elapsed_ms = now - s_stage_start_tick;

  if ((s_state == MOTOR_SWEEP_SETTLING) && (elapsed_ms >= MOTOR_PWM_SETTLE_MS))
  {
    s_sample_start_ticks = CprCalibration_GetTicks(s_active_wheel);
    s_sample_start_tick = now;
    s_stage_start_tick = now;
    s_state = MOTOR_SWEEP_SAMPLING;
    return;
  }

  if ((s_state == MOTOR_SWEEP_SAMPLING) && (elapsed_ms >= MOTOR_PWM_SAMPLE_MS))
  {
    uint32_t sample_elapsed_ms = now - s_sample_start_tick;
    MotorSweep_RecordSample(sample_elapsed_ms);

    if (s_pwm_percent >= MOTOR_PWM_MAX_PERCENT)
    {
      MotorSweep_AllOff();
      s_state = MOTOR_SWEEP_IDLE;
      {
        char message[48];
        (void)snprintf(message, sizeof(message), "SWEEP_DONE,%s\r\n",
                       s_wheel_names[s_active_wheel]);
        MotorSweep_Send(message);
      }
      return;
    }

    s_pwm_percent += MOTOR_PWM_STEP_PERCENT;
    MotorSweep_SetDuty(s_active_wheel, s_pwm_percent);
    s_stage_start_tick = now;
    s_state = MOTOR_SWEEP_SETTLING;
  }
}

void MotorPwmSweep_PrintMatrix(void)
{
  uint32_t row;
  uint32_t wheel;
  char line[96];

  MotorSweep_Send("PWM_MATRIX_BEGIN\r\n");
  for (row = 0U; row < MOTOR_PWM_STEP_COUNT; ++row)
  {
    (void)snprintf(line, sizeof(line), "%lu\r\n",
                   (unsigned long)((row + 1U) * MOTOR_PWM_STEP_PERCENT));
    MotorSweep_Send(line);
  }
  MotorSweep_Send("PWM_MATRIX_END\r\n");
  MotorSweep_Send("RPM_MATRIX_BEGIN,FL,FR,RL,RR\r\n");

  for (row = 0U; row < MOTOR_PWM_STEP_COUNT; ++row)
  {
    uint32_t used = 0U;

    line[0] = '\0';
    for (wheel = 0U; wheel < CPR_WHEEL_TOTAL; ++wheel)
    {
      int written;

      if (s_rpm_valid[row][wheel] == 0U)
      {
        written = snprintf(&line[used], sizeof(line) - used,
                           (wheel == 0U) ? "NA" : ",NA");
      }
      else
      {
        uint64_t rpm_centi = s_rpm_matrix_centi[row][wheel];
        char rpm_whole[U64_FORMAT_BUFFER_SIZE];

        U64FormatDecimal(rpm_centi / 100ULL, rpm_whole, sizeof(rpm_whole));
        written = snprintf(&line[used], sizeof(line) - used,
                           (wheel == 0U) ? "%s.%02lu" : ",%s.%02lu",
                           rpm_whole, (unsigned long)(rpm_centi % 100ULL));
      }

      if ((written < 0) || ((uint32_t)written >= (sizeof(line) - used)))
      {
        line[sizeof(line) - 1U] = '\0';
        break;
      }
      used += (uint32_t)written;
    }

    MotorSweep_Send(line);
    MotorSweep_Send("\r\n");
  }

  MotorSweep_Send("RPM_MATRIX_END\r\n");
}
