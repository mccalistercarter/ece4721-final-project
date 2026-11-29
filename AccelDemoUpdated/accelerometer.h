// accelerometer.h - Impact detection module for the package monitor
//
// The rest of the system only uses these functions. It doesn't need to know
// the sensor is an MPU6500 or that it's on I2C.

#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include <stdint.h>
#include <stdbool.h>


bool Accelerometer_Init(void); //Setup I2C and the sensor for 16g and call it after System_Init()

void Accelerometer_Update(void); // Read the sensor once for impact, this will be called by the scheduler

bool Accelerometer_ImpactDetected(void); // Stays true once detecting an impact and will stay until cleared

int32_t Accelerometer_GetPeakMg(void); // Strongest impact since the last clear, in mg

void Accelerometer_ClearImpact(void); // Will be called by the system after it has logged/handled the impact.

void Accelerometer_GetXYZ(int16_t *x, int16_t *y, int16_t *z); // Latest reading in mg (for display maybe bluetooth).

#endif