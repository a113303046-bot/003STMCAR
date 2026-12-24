#ifndef LINE_PID_H
#define LINE_PID_H

#include <stdint.h>

void LinePid_Init(float base_pwm_percent);
void LinePid_Reset(void);
float LinePid_Update(int32_t weighted_position,
                     uint32_t black_sensor_count,
                     uint32_t elapsed_ms);

#endif /* LINE_PID_H */
