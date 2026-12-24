#include "cpr_calibration.h"
#include "line_follower.h"
#include "motor_pwm_sweep.h"
#include "rpm_calculation.h"
#include "u64_format.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPR_WHEEL_COUNT 4U
#define CPR_INPUT_BUFFER_SIZE 80U
#define CPR_MAX_TURNS 1000000UL
#define CPR_RPM_SAMPLE_MS 500U
#define CPR_DEFAULT_CPR_MILLI 576000ULL

typedef struct
{
  TIM_HandleTypeDef *timer;
  uint16_t last_hw_count;
  int64_t total_ticks;
  int64_t start_ticks;
  int64_t last_delta;
  uint64_t cpr_milli;
  uint32_t measured_turns;
  uint8_t measuring;
  uint8_t has_result;
} CprWheelState;

static UART_HandleTypeDef *s_uart;
static CprWheelState s_wheels[CPR_WHEEL_COUNT];
static const char *s_wheel_names[CPR_WHEEL_COUNT] = {"FL", "FR", "RL", "RR"};
static char s_input[CPR_INPUT_BUFFER_SIZE];
static uint32_t s_input_length;
static uint8_t s_input_overflow;
static uint8_t s_skip_line_feed;
static int64_t s_rpm_last_ticks[CPR_WHEEL_COUNT];
static uint32_t s_rpm_last_tick;
static uint8_t s_rpm_enabled;
static volatile uint8_t s_line_toggle_pending;

static void CprSend(const char *text)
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

static void CprUpdateCounters(void)
{
  uint32_t i;

  for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
  {
    uint16_t current_count;
    uint16_t wrapped_delta;
    int32_t signed_delta;

    if (s_wheels[i].timer == NULL)
    {
      continue;
    }

    current_count = (uint16_t)__HAL_TIM_GET_COUNTER(s_wheels[i].timer);
    wrapped_delta = (uint16_t)(current_count - s_wheels[i].last_hw_count);

    /* The polling interval must stay short enough that fewer than 32768
       encoder ticks occur between samples; manual calibration is well below it. */
    if (wrapped_delta <= 32767U)
    {
      signed_delta = (int32_t)wrapped_delta;
    }
    else
    {
      signed_delta = (int32_t)wrapped_delta - 65536;
    }

    s_wheels[i].total_ticks += signed_delta;
    s_wheels[i].last_hw_count = current_count;
  }
}

static int32_t CprFindWheel(const char *name)
{
  uint32_t i;

  if (name == NULL)
  {
    return -1;
  }

  for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
  {
    if (strcmp(name, s_wheel_names[i]) == 0)
    {
      return (int32_t)i;
    }
  }

  return -1;
}

static uint64_t CprMagnitude(int64_t value)
{
  if (value < 0)
  {
    return (uint64_t)(-(value + 1)) + 1ULL;
  }

  return (uint64_t)value;
}

static void CprPrintResult(uint32_t index)
{
  char message[160];
  char delta_text[U64_FORMAT_BUFFER_SIZE];
  char cpr_whole[U64_FORMAT_BUFFER_SIZE];
  uint64_t magnitude;
  uint64_t cpr_milli;
  const char *sign;

  if ((index >= CPR_WHEEL_COUNT) || (s_wheels[index].has_result == 0U))
  {
    return;
  }

  magnitude = CprMagnitude(s_wheels[index].last_delta);
  sign = (s_wheels[index].last_delta < 0) ? "-" : "";
  cpr_milli = ((magnitude * 1000ULL) + (s_wheels[index].measured_turns / 2U)) /
              s_wheels[index].measured_turns;
  s_wheels[index].cpr_milli = cpr_milli;
  U64FormatDecimal(magnitude, delta_text, sizeof(delta_text));
  U64FormatDecimal(cpr_milli / 1000ULL, cpr_whole, sizeof(cpr_whole));

  (void)snprintf(message, sizeof(message),
                 "RESULT %s delta=%s%s ticks turns=%lu CPR=%s.%03lu ticks/output-rev\r\n",
                 s_wheel_names[index], sign, delta_text,
                 (unsigned long)s_wheels[index].measured_turns,
                 cpr_whole, (unsigned long)(cpr_milli % 1000ULL));
  CprSend(message);
}

static void CprPrintHelp(void)
{
  CprSend("Commands:\r\n");
  CprSend("  START <FL|FR|RL|RR>       Save the encoder count\r\n");
  CprSend("  STOP <wheel> <turns>      Finish after known full output-shaft turns\r\n");
  CprSend("  SHOW                      Print the current CPR value for each wheel\r\n");
  CprSend("  RPM ON                    Stream all four RPM values every 500 ms\r\n");
  CprSend("  RPM OFF                   Stop the RPM stream\r\n");
  CprSend("  SWEEP <wheel>             Sweep one motor from 25% to 100% PWM\r\n");
  CprSend("  1 / 2 / 3 / 4             One-key sweep: FL / FR / RL / RR\r\n");
  CprSend("  ABORT                     Stop the active PWM sweep immediately\r\n");
  CprSend("  LINE ON|OFF               Start or stop five-sensor black-line following\r\n");
  CprSend("  Blue button               Toggle line following start/pause\r\n");
  CprSend("  MATRIX                    Print PWM and RPM matrices\r\n");
  CprSend("  HELP                      Show this help\r\n");
  CprSend("For CPR calibration, rotate the output shaft by hand with motor power off.\r\n");
}

static void CprPrintSummary(void)
{
  uint32_t i;

  for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
  {
    if (s_wheels[i].has_result != 0U)
    {
      CprPrintResult(i);
    }
    else
    {
      char message[96];
      char cpr_whole[U64_FORMAT_BUFFER_SIZE];

      U64FormatDecimal(s_wheels[i].cpr_milli / 1000ULL,
                       cpr_whole, sizeof(cpr_whole));
      (void)snprintf(message, sizeof(message),
                     "DEFAULT %s CPR=%s.%03lu ticks/output-rev\r\n",
                     s_wheel_names[i], cpr_whole,
                     (unsigned long)(s_wheels[i].cpr_milli % 1000ULL));
      CprSend(message);
    }
  }
}

static void CprPrintRpmSample(uint32_t elapsed_ms)
{
  char message[192];
  uint64_t rpm_centi[CPR_WHEEL_COUNT];
  char rpm_whole[CPR_WHEEL_COUNT][U64_FORMAT_BUFFER_SIZE];
  uint32_t i;

  for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
  {
    int64_t delta_ticks = s_wheels[i].total_ticks - s_rpm_last_ticks[i];
    rpm_centi[i] = RpmCalculation_Centi(delta_ticks,
                                        s_wheels[i].cpr_milli,
                                        elapsed_ms);
    U64FormatDecimal(rpm_centi[i] / 100ULL,
                     rpm_whole[i], sizeof(rpm_whole[i]));
    s_rpm_last_ticks[i] = s_wheels[i].total_ticks;
  }

  (void)snprintf(message, sizeof(message),
                 "RPM %lums FL=%s.%02lu FR=%s.%02lu RL=%s.%02lu RR=%s.%02lu rpm\r\n",
                 (unsigned long)elapsed_ms,
                 rpm_whole[0], (unsigned long)(rpm_centi[0] % 100ULL),
                 rpm_whole[1], (unsigned long)(rpm_centi[1] % 100ULL),
                 rpm_whole[2], (unsigned long)(rpm_centi[2] % 100ULL),
                 rpm_whole[3], (unsigned long)(rpm_centi[3] % 100ULL));
  CprSend(message);
}

static void CprUpdateRpmStream(void)
{
  uint32_t now;
  uint32_t elapsed_ms;

  if (s_rpm_enabled == 0U)
  {
    return;
  }

  now = HAL_GetTick();
  elapsed_ms = now - s_rpm_last_tick;
  if (elapsed_ms < CPR_RPM_SAMPLE_MS)
  {
    return;
  }

  s_rpm_last_tick = now;
  CprPrintRpmSample(elapsed_ms);
}

static void CprStartSweep(int32_t index)
{
  uint32_t i;

  if ((index < 0) || (index >= (int32_t)CPR_WHEEL_COUNT))
  {
    CprSend("Usage: SWEEP <FL|FR|RL|RR>\r\n");
    return;
  }

  if (s_rpm_enabled != 0U)
  {
    CprSend("Send RPM OFF before starting a PWM sweep.\r\n");
    return;
  }

  if (LineFollower_IsActive() != 0U)
  {
    CprSend("Send LINE OFF before starting a PWM sweep.\r\n");
    return;
  }

  for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
  {
    if (s_wheels[i].measuring != 0U)
    {
      CprSend("Finish or abort the CPR measurement before a PWM sweep.\r\n");
      return;
    }
  }

  MotorPwmSweep_Start((CprWheel)index);
}

static void CprStartLineFollower(void)
{
  uint32_t i;

  if (LineFollower_IsActive() != 0U)
  {
    CprSend("Line following is already active.\r\n");
    return;
  }
  if ((s_rpm_enabled != 0U) || (MotorPwmSweep_IsActive() != 0U))
  {
    CprSend("Stop RPM streaming and finish the PWM sweep before line following.\r\n");
    return;
  }
  for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
  {
    if (s_wheels[i].measuring != 0U)
    {
      CprSend("Finish the CPR measurement before starting line following.\r\n");
      return;
    }
  }

  LineFollower_Start();
  if (LineFollower_IsSpeedPidActive() != 0U)
  {
    CprSend("Line following started with line and wheel-speed PID active.\r\n");
  }
  else
  {
    CprSend("Line following started; wheel-speed PID is inactive. Sweep all wheels or set LINE_BASE_SPEED_RPM before restarting LINE.\r\n");
  }
}

static void CprToggleLineFollower(void)
{
  if (LineFollower_IsActive() != 0U)
  {
    LineFollower_Stop();
    CprSend("Line following paused by blue button; all motors are off.\r\n");
    return;
  }

  CprStartLineFollower();
}

static void CprProcessLine(char *line)
{
  char *command;
  char *wheel_name;
  char *turns_text;
  char *extra;
  int32_t index;

  command = strtok(line, " \t");
  if (command == NULL)
  {
    return;
  }

  if (strcmp(command, "HELP") == 0)
  {
    CprPrintHelp();
    return;
  }

  if (strcmp(command, "SHOW") == 0)
  {
    CprPrintSummary();
    return;
  }

  if (strcmp(command, "SWEEP") == 0)
  {
    wheel_name = strtok(NULL, " \t");
    extra = strtok(NULL, " \t");
    index = CprFindWheel(wheel_name);
    if ((index < 0) || (extra != NULL))
    {
      CprSend("Usage: SWEEP <FL|FR|RL|RR>\r\n");
      return;
    }

    CprStartSweep(index);
    return;
  }

  if (strcmp(command, "LINE") == 0)
  {
    char *mode = strtok(NULL, " \t");
    extra = strtok(NULL, " \t");
    if ((mode == NULL) || (extra != NULL))
    {
      CprSend("Usage: LINE ON|OFF\r\n");
      return;
    }

    if (strcmp(mode, "ON") == 0)
    {
      CprStartLineFollower();
      return;
    }

    if (strcmp(mode, "OFF") == 0)
    {
      if (LineFollower_IsActive() == 0U)
      {
        CprSend("Line following is already stopped.\r\n");
        return;
      }
      LineFollower_Stop();
      CprSend("Line following stopped; all motors are off.\r\n");
      return;
    }

    CprSend("Usage: LINE ON|OFF\r\n");
    return;
  }

  if (strcmp(command, "ABORT") == 0)
  {
    extra = strtok(NULL, " \t");
    if (extra != NULL)
    {
      CprSend("Usage: ABORT\r\n");
      return;
    }
    MotorPwmSweep_Abort();
    return;
  }

  if (strcmp(command, "MATRIX") == 0)
  {
    if (MotorPwmSweep_IsActive() != 0U)
    {
      CprSend("Finish or abort the active sweep before printing matrices.\r\n");
      return;
    }
    MotorPwmSweep_PrintMatrix();
    return;
  }

  if (strcmp(command, "RPM") == 0)
  {
    char *mode = strtok(NULL, " \t");
    extra = strtok(NULL, " \t");
    if ((mode == NULL) || (extra != NULL))
    {
      CprSend("Usage: RPM ON|OFF\r\n");
      return;
    }

    if (strcmp(mode, "ON") == 0)
    {
      uint32_t i;

      for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
      {
        if ((s_wheels[i].cpr_milli == 0ULL) || (s_wheels[i].measuring != 0U))
        {
          CprSend("Set all four CPR values first; finish or stop any active measurement.\r\n");
          return;
        }
      }

      if (MotorPwmSweep_IsActive() != 0U)
      {
        CprSend("Finish or abort the PWM sweep before starting RPM streaming.\r\n");
        return;
      }

      if (LineFollower_IsActive() != 0U)
      {
        CprSend("Send LINE OFF before starting RPM streaming.\r\n");
        return;
      }

      CprUpdateCounters();
      for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
      {
        s_rpm_last_ticks[i] = s_wheels[i].total_ticks;
      }
      s_rpm_last_tick = HAL_GetTick();
      s_rpm_enabled = 1U;
      CprSend("RPM stream started; reporting every 500 ms.\r\n");
      return;
    }

    if (strcmp(mode, "OFF") == 0)
    {
      s_rpm_enabled = 0U;
      CprSend("RPM stream stopped.\r\n");
      return;
    }

    CprSend("Usage: RPM ON|OFF\r\n");
    return;
  }

  if (strcmp(command, "START") == 0)
  {
    wheel_name = strtok(NULL, " \t");
    extra = strtok(NULL, " \t");
    index = CprFindWheel(wheel_name);
    if ((index < 0) || (extra != NULL))
    {
      CprSend("Usage: START <FL|FR|RL|RR>\r\n");
      return;
    }

    if (s_wheels[index].measuring != 0U)
    {
      CprSend("That wheel already has a measurement in progress.\r\n");
      return;
    }

    if (s_rpm_enabled != 0U)
    {
      CprSend("Send RPM OFF before starting another CPR measurement.\r\n");
      return;
    }

    if (MotorPwmSweep_IsActive() != 0U)
    {
      CprSend("Finish or abort the PWM sweep before starting a CPR measurement.\r\n");
      return;
    }

    if (LineFollower_IsActive() != 0U)
    {
      CprSend("Send LINE OFF before starting a CPR measurement.\r\n");
      return;
    }

    CprUpdateCounters();
    s_wheels[index].start_ticks = s_wheels[index].total_ticks;
    s_wheels[index].measuring = 1U;
    (void)snprintf(s_input, sizeof(s_input),
                   "Started %s. Rotate its output shaft, then enter STOP %s <turns>.\r\n",
                   s_wheel_names[index], s_wheel_names[index]);
    CprSend(s_input);
    return;
  }

  if (strcmp(command, "STOP") == 0)
  {
    char *end;
    unsigned long turns;

    wheel_name = strtok(NULL, " \t");
    turns_text = strtok(NULL, " \t");
    extra = strtok(NULL, " \t");
    index = CprFindWheel(wheel_name);
    if ((index < 0) || (turns_text == NULL) || (extra != NULL) ||
        (turns_text[0] == '-'))
    {
      CprSend("Usage: STOP <FL|FR|RL|RR> <positive full turns>\r\n");
      return;
    }

    turns = strtoul(turns_text, &end, 10);
    if ((*end != '\0') || (turns == 0UL) || (turns > CPR_MAX_TURNS))
    {
      CprSend("Turn count must be a positive integer.\r\n");
      return;
    }

    if (s_wheels[index].measuring == 0U)
    {
      CprSend("Send START for that wheel first.\r\n");
      return;
    }

    CprUpdateCounters();
    s_wheels[index].last_delta = s_wheels[index].total_ticks - s_wheels[index].start_ticks;
    s_wheels[index].measured_turns = (uint32_t)turns;
    s_wheels[index].measuring = 0U;
    s_wheels[index].has_result = 1U;
    CprPrintResult((uint32_t)index);
    return;
  }

  CprSend("Unknown command. Enter HELP.\r\n");
}

static void CprFinishInputLine(void)
{
  CprSend("\r\n");
  if (s_input_overflow == 0U)
  {
    s_input[s_input_length] = '\0';
    CprProcessLine(s_input);
  }
  else
  {
    CprSend("Command discarded.\r\n");
  }
  s_input_length = 0U;
  s_input_overflow = 0U;
  CprSend("> ");
}

void CprCalibration_Init(UART_HandleTypeDef *uart,
                         TIM_HandleTypeDef *left_front_timer,
                         TIM_HandleTypeDef *right_front_timer,
                         TIM_HandleTypeDef *left_rear_timer,
                         TIM_HandleTypeDef *right_rear_timer)
{
  uint32_t i;

  s_uart = uart;
  (void)memset(s_wheels, 0, sizeof(s_wheels));
  (void)memset(s_input, 0, sizeof(s_input));
  (void)memset(s_rpm_last_ticks, 0, sizeof(s_rpm_last_ticks));
  s_input_length = 0U;
  s_input_overflow = 0U;
  s_skip_line_feed = 0U;
  s_rpm_last_tick = 0U;
  s_rpm_enabled = 0U;
  s_line_toggle_pending = 0U;

  s_wheels[0].timer = left_front_timer;
  s_wheels[1].timer = right_front_timer;
  s_wheels[2].timer = left_rear_timer;
  s_wheels[3].timer = right_rear_timer;

  for (i = 0U; i < CPR_WHEEL_COUNT; ++i)
  {
    s_wheels[i].cpr_milli = CPR_DEFAULT_CPR_MILLI;
    if (s_wheels[i].timer != NULL)
    {
      s_wheels[i].last_hw_count = (uint16_t)__HAL_TIM_GET_COUNTER(s_wheels[i].timer);
    }
  }

  CprSend("\r\nMotors stopped. Press the blue button to start/pause line following.\r\n");
  if (LineFollower_IsSpeedPidActive() == 0U)
  {
    CprSend("Wheel-speed PID needs sweep data at the configured line base PWM or LINE_BASE_SPEED_RPM.\r\n");
  }
  CprSend("All wheels default to 576 CPR; use START/STOP to recalibrate.\r\n");
  CprSend("Press 1/2/3/4 for a one-key PWM sweep of FL/FR/RL/RR.\r\n");
  CprSend("Wheel CPR calibration ready at 115200 baud. Type HELP.\r\n> ");
}

void CprCalibration_Poll(void)
{
  uint8_t received;
  char echo[2];

  CprUpdateCounters();
  if (s_line_toggle_pending != 0U)
  {
    s_line_toggle_pending = 0U;
    CprToggleLineFollower();
  }
  CprUpdateRpmStream();
  if (s_uart == NULL)
  {
    return;
  }

  if (HAL_UART_Receive(s_uart, &received, 1U, 1U) != HAL_OK)
  {
    return;
  }

  CprUpdateCounters();

  if (received == '\r')
  {
    CprFinishInputLine();
    s_skip_line_feed = 1U;
    return;
  }

  if (received == '\n')
  {
    if (s_skip_line_feed != 0U)
    {
      s_skip_line_feed = 0U;
    }
    else
    {
      CprFinishInputLine();
    }
    return;
  }

  s_skip_line_feed = 0U;

  if ((received == '\b') || (received == 0x7FU))
  {
    if ((s_input_length > 0U) && (s_input_overflow == 0U))
    {
      --s_input_length;
      CprSend("\b \b");
    }
    return;
  }

  if ((received >= 'a') && (received <= 'z'))
  {
    received = (uint8_t)(received - 'a' + 'A');
  }

  if ((s_input_length == 0U) && (s_input_overflow == 0U) &&
      (received >= '1') && (received <= '4'))
  {
    uint32_t wheel_index = (uint32_t)(received - '1');

    echo[0] = (char)received;
    echo[1] = '\0';
    CprSend(echo);
    (void)snprintf(s_input, sizeof(s_input), "SWEEP %s", s_wheel_names[wheel_index]);
    s_input_length = (uint32_t)strlen(s_input);
    CprFinishInputLine();
    return;
  }

  if ((received >= 0x20U) && (received <= 0x7EU) && (s_input_overflow == 0U))
  {
    if (s_input_length < (CPR_INPUT_BUFFER_SIZE - 1U))
    {
      s_input[s_input_length++] = (char)received;
      echo[0] = (char)received;
      echo[1] = '\0';
      CprSend(echo);
    }
    else
    {
      s_input_overflow = 1U;
      CprSend("\r\nInput too long; line will be discarded.\r\n");
    }
  }
}

void CprCalibration_RequestLineToggle(void)
{
  s_line_toggle_pending = 1U;
}

uint64_t CprCalibration_GetCprMilli(CprWheel wheel)
{
  if (((int32_t)wheel < 0) || (wheel >= CPR_WHEEL_TOTAL))
  {
    return 0ULL;
  }

  return s_wheels[(uint32_t)wheel].cpr_milli;
}

int64_t CprCalibration_GetTicks(CprWheel wheel)
{
  if (((int32_t)wheel < 0) || (wheel >= CPR_WHEEL_TOTAL))
  {
    return 0;
  }

  return s_wheels[(uint32_t)wheel].total_ticks;
}

uint8_t CprCalibration_GetEncoderCount(CprWheel wheel, uint16_t *count)
{
  if (((int32_t)wheel < 0) || (wheel >= CPR_WHEEL_TOTAL) ||
      (count == NULL) || (s_wheels[(uint32_t)wheel].timer == NULL))
  {
    return 0U;
  }

  /* The counter register read is atomic on the Cortex-M4. */
  *count = (uint16_t)__HAL_TIM_GET_COUNTER(s_wheels[(uint32_t)wheel].timer);
  return 1U;
}
