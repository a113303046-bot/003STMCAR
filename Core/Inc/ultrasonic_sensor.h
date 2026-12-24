#ifndef ULTRASONIC_SENSOR_H
#define ULTRASONIC_SENSOR_H

#include <stdint.h>

void UltrasonicSensor_Init(void);
/* Returns 1 when a valid echo was measured, otherwise 0. */
uint8_t UltrasonicSensor_ReadDistanceCm(uint32_t *distance_cm);

#endif /* ULTRASONIC_SENSOR_H */
