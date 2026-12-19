#include "rpm_calculation.h"

static uint64_t RpmMagnitude(int64_t value)
{
  if (value < 0)
  {
    return (uint64_t)(-(value + 1)) + 1ULL;
  }

  return (uint64_t)value;
}

uint64_t RpmCalculation_Centi(int64_t delta_ticks,
                              uint64_t cpr_milli,
                              uint32_t elapsed_ms)
{
  uint64_t magnitude;
  uint64_t numerator;
  uint64_t denominator;
  uint64_t quotient;
  uint64_t remainder;

  if ((cpr_milli == 0ULL) || (elapsed_ms == 0U))
  {
    return 0ULL;
  }

  magnitude = RpmMagnitude(delta_ticks);
  if (magnitude > (UINT64_MAX / 6000000000ULL))
  {
    return UINT64_MAX;
  }
  if (cpr_milli > (UINT64_MAX / elapsed_ms))
  {
    return 0ULL;
  }

  /* CPR is stored in thousandths; the result is RPM in hundredths. */
  numerator = magnitude * 6000000000ULL;
  denominator = cpr_milli * elapsed_ms;
  quotient = numerator / denominator;
  remainder = numerator % denominator;
  if (remainder >= ((denominator / 2ULL) + (denominator % 2ULL)))
  {
    ++quotient;
  }
  return quotient;
}
