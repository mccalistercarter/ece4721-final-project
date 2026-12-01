// accelerometer.c - Impact detection module for the package monitor (Ported from the I2C in class demo as specified below)
//
// Utilizes much of the lis3dh.c logic and bus
// Most of the math for the accelerometer reading is done in this file or calls functions from other headers.
// (lis3dh_i2c.c). This file adds the project logic: an impact is any reading
// whose total acceleration is above IMPACT_THRESHOLD_MG.

#include <stdint.h>
#include <stdbool.h>
#include <math.h>                 // sqrtf, only used once per event
#include "driverlib/sysctl.h"     // SysCtlDelay, SysCtlClockGet
#include "accelerometer.h"
#include "lis3dh.h"
#include "lis3dh_i2c.h"

// Impact threshold in mg. At rest the total is about 1000 mg (gravity), so
// this must be well above that. Start at 3 g and tune by testing real knocks.
#define IMPACT_THRESHOLD_MG  3000

// Latest reading in mg
static int16_t accel_x = 0, accel_y = 0, accel_z = 0;

// Latched impact flag: SET here, CLEARED only by Accelerometer_ClearImpact()
static bool    impact_flag    = false;
static int32_t impact_peak_sq = 0;   // largest |a|^2 since last clear (mg^2)

bool Accelerometer_Init(void)
{
    I2C_Bus_Init();                          // I2C0 on PB2 (SCL) / PB3 (SDA)

    // The MPU6500 needs time after power-up before it responds.
    // SysCtlDelay loops take 3 clocks, so clock/30 is about 100 ms.
    SysCtlDelay(SysCtlClockGet() / 30);

    LIS3DH_Init(&i2c_bus);                   // wake up, ±16 g

    return (LIS3DH_ReadID(&i2c_bus) == LIS3DH_ID);
}

void Accelerometer_Update(void)
{
    int32_t mag_sq;

    // One I2C read of X, Y, Z (about 1 ms at 100 kHz)
    LIS3DH_ReadXYZ(&i2c_bus, &accel_x, &accel_y, &accel_z);

    // Total acceleration squared, so no sqrt is needed on every reading:
    //   |a|^2 = x^2 + y^2 + z^2,  compared with threshold^2
    // Max value 3 x 16000^2 = 768,000,000 fits in int32.
    mag_sq = (int32_t)accel_x * accel_x
           + (int32_t)accel_y * accel_y
           + (int32_t)accel_z * accel_z;

    if(mag_sq > (int32_t)IMPACT_THRESHOLD_MG * IMPACT_THRESHOLD_MG)
    {
        impact_flag = true;                  // latch until cleared
        if(mag_sq > impact_peak_sq)
        {
            impact_peak_sq = mag_sq;         // keep the strongest hit
        }
    }
}

bool Accelerometer_ImpactDetected(void)
{
    return impact_flag;
}

int32_t Accelerometer_GetPeakMg(void)
{
    // Convert the stored squared peak back to mg. Only done when an event is
    // reported, not on every reading.
    return (int32_t)sqrtf((float)impact_peak_sq);
}

void Accelerometer_ClearImpact(void)
{
    impact_flag    = false;
    impact_peak_sq = 0;
}

void Accelerometer_GetXYZ(int16_t *x, int16_t *y, int16_t *z)
{
    *x = accel_x;
    *y = accel_y;
    *z = accel_z;
}
