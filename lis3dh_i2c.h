// lis3dh_i2c.h - I2C bus for the LIS3DH driver (I2C0 on PB2/PB3)

#ifndef LIS3DH_I2C_H
#define LIS3DH_I2C_H

#include "lis3dh.h"

// Set up I2C0 on PB2 (SCL) and PB3 (SDA) at 100 kHz.
void I2C_Bus_Init(void);

// Pass this to the LIS3DH functions to use the sensor on I2C.
extern const LIS3DH_Bus i2c_bus;

#endif
