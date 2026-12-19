#ifndef RPM_CALCULATION_H
#define RPM_CALCULATION_H

#include <stdint.h>

/*
 * Calculate absolute RPM in hundredths from encoder ticks, CPR in thousandths,
 * and the actual sample interval in milliseconds.
 */
uint64_t RpmCalculation_Centi(int64_t delta_ticks,
                              uint64_t cpr_milli,
                              uint32_t elapsed_ms);

#endif /* RPM_CALCULATION_H */
