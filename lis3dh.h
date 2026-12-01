// lis3dh.h - LIS3DH accelerometer driver EDITED FROM IN CLASS DEMO
// Changes include replacing LIS3DH registers to MPU6500 registers 
// This includes: (WHO_AM_I 0x75, PWR_MGMT_1 0x6B, ACCEL_CONFIG 0x1C, data 0x3B, ID 0x70).
// All function names kept the same from the demo
//
// The driver only knows about LIS3DH registers.  It doesn't know whether the
// sensor is on I2C or SPI: it reads and writes registers through a "bus",
// which is a pair of functions.  lis3dh_i2c.c and lis3dh_spi.c each provide
// one.  Everything in lis3dh.c is the same for both buses.

#ifndef LIS3DH_H
#define LIS3DH_H

#include <stdint.h>
#include <stdbool.h>

// LIS3DH registers used by this example (see the LIS3DH datasheet) 
// THIS IS CHANGED TO SUPPORT THE MPU6500 ACCEL

#define LIS3DH_WHO_AM_I     0x75    // This will identify the chip
#define LIS3DH_PWR_MGMT_1   0x6B    // power: 0x00 = wake up, internal clock
#define LIS3DH_ACCEL_CONFIG 0x1C    // full-scale range: bits 4:3
#define LIS3DH_OUT_X_L      0x3B    // first of 6 data bytes for MPU6500: XH XL YH YL ZH ZL

#define LIS3DH_ID           0x70    // what WHO_AM_I should read

// A bus: the two functions the driver uses to talk to one sensor.
//
// read_registers and write_register are "function pointers": variables
// that hold a function instead of a number.  The (*name) in parentheses is
// what makes it a pointer to a function; the rest is the same as an
// ordinary function declaration.  lis3dh_i2c.c fills them in with its I2C
// functions, and lis3dh_spi.c with its SPI functions.  In lis3dh.c,
//     bus->read_registers(reg, data, 6);
// calls whichever function this bus holds, so the same driver code works
// on both buses.
typedef struct
{
    const char *name;   // "I2C" or "SPI", for printing

    // Read "count" registers in a row, starting at "reg", into data[].
    void (*read_registers)(uint8_t reg, uint8_t *data, uint32_t count);

    // Write one register.
    void (*write_register)(uint8_t reg, uint8_t value);
} LIS3DH_Bus;

// Read the WHO_AM_I register.  Should return LIS3DH_ID (0x33).
uint8_t LIS3DH_ReadID(const LIS3DH_Bus *bus);

// Turn the sensor on: 100 readings a second, X/Y/Z, +/-2g, high resolution.
void LIS3DH_Init(const LIS3DH_Bus *bus);

// Read the latest X, Y and Z, in mg (1000 mg = 1 g).
void LIS3DH_ReadXYZ(const LIS3DH_Bus *bus, int16_t *x, int16_t *y, int16_t *z);

#endif
