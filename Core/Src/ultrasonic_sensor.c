#include "main.h"
#include "ultrasonic_sensor.h"

#include <stddef.h>
#include <stdint.h>

#define ULTRASONIC_ECHO_TIMEOUT_US 25000U
#define ULTRASONIC_TRIGGER_PULSE_US 10U

static uint32_t s_cycles_per_us;

static void UltrasonicSensor_DelayUs(uint32_t delay_us)
{
  uint32_t start_cycles = DWT->CYCCNT;
  uint32_t delay_cycles = delay_us * s_cycles_per_us;

  while ((uint32_t)(DWT->CYCCNT - start_cycles) < delay_cycles)
  {
    /* Wait for the Cortex-M cycle counter. */
  }
}

static uint8_t UltrasonicSensor_WaitForEcho(GPIO_PinState level,
                                             uint32_t timeout_us)
{
  uint32_t start_cycles = DWT->CYCCNT;
  uint32_t timeout_cycles = timeout_us * s_cycles_per_us;

  while (HAL_GPIO_ReadPin(US_ECHO_GPIO_Port, US_ECHO_Pin) != level)
  {
    if ((uint32_t)(DWT->CYCCNT - start_cycles) >= timeout_cycles)
    {
      return 0U;
    }
  }

  return 1U;
}

void UltrasonicSensor_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  s_cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);
}

uint8_t UltrasonicSensor_ReadDistanceCm(uint32_t *distance_cm)
{
  uint32_t echo_start_cycles;
  uint32_t echo_width_cycles;
  uint32_t echo_width_us;

  if ((distance_cm == NULL) || (s_cycles_per_us == 0U))
  {
    return 0U;
  }

  /* Clear a stale echo before starting another HC-SR04 measurement. */
  if (UltrasonicSensor_WaitForEcho(GPIO_PIN_RESET,
                                  ULTRASONIC_ECHO_TIMEOUT_US) == 0U)
  {
    return 0U;
  }

  UltrasonicSensor_DelayUs(2U);
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_SET);
  UltrasonicSensor_DelayUs(ULTRASONIC_TRIGGER_PULSE_US);
  HAL_GPIO_WritePin(US_TRIG_GPIO_Port, US_TRIG_Pin, GPIO_PIN_RESET);

  if (UltrasonicSensor_WaitForEcho(GPIO_PIN_SET,
                                  ULTRASONIC_ECHO_TIMEOUT_US) == 0U)
  {
    return 0U;
  }

  echo_start_cycles = DWT->CYCCNT;
  if (UltrasonicSensor_WaitForEcho(GPIO_PIN_RESET,
                                  ULTRASONIC_ECHO_TIMEOUT_US) == 0U)
  {
    return 0U;
  }

  echo_width_cycles = (uint32_t)(DWT->CYCCNT - echo_start_cycles);
  echo_width_us = echo_width_cycles / s_cycles_per_us;
  *distance_cm = (echo_width_us + 29U) / 58U;
  return 1U;
}
