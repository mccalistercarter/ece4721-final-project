// lis3dh.c - LIS3DH accelerometer driver
//
// Nothing in this file depends on the bus.  Every register access goes
// through bus->read_registers() or bus->write_register(), which call the
// I2C or SPI functions held in the bus (see LIS3DH_Bus in lis3dh.h).

#include <stdint.h>
#include "lis3dh.h"
#include <stdbool.h>

//Set impact threshold in mg, can be changed from 3000 im just guessing here
#define IMPACT_THRESHOLD_MG  3000

// Latched flag: set here, cleared only by the system/scheduler.
static bool    impact_flag    = false;
static int32_t impact_peak_sq = 0;     // largest |a|^2 seen since the last clear (mg^2)

// Call after every LIS3DH_ReadXYZ(). Uses the squared magnitude so no sqrt is needed:
//   |a|^2 = x^2 + y^2 + z^2  compared with  threshold^2
// Largest possible value: 3 x 16000^2 = 768,000,000, which fits in int32 (max ~2.1 billion).

void Impact_Check(int16_t x, int16_t y, int16_t z)
{
    int32_t mag_sq = (int32_t)x * x + (int32_t)y * y + (int32_t)z * z;

    if(mag_sq > (int32_t)IMPACT_THRESHOLD_MG * IMPACT_THRESHOLD_MG)
    {
        impact_flag = true;                 // stays true until cleared
        if(mag_sq > impact_peak_sq)
        {
            impact_peak_sq = mag_sq;        // remember the strongest hit
        }
    }
}

bool    Impact_Detected(void)  { return impact_flag; }

int32_t Impact_PeakSq(void)    { return impact_peak_sq; }

// The scheduler/system calls this after it has handled the event.
void Impact_Clear(void)
{
    impact_flag    = false;
    impact_peak_sq = 0;
}

uint8_t LIS3DH_ReadID(const LIS3DH_Bus *bus)
{
    uint8_t id;

    bus->read_registers(LIS3DH_WHO_AM_I, &id, 1);
    return id;
}

void LIS3DH_Init(const LIS3DH_Bus *bus) //Configured for MPU6500
{
    // PWR_MGMT_1 = 0x00:
    //   The MPU6500 starts in SLEEP mode (bit 6 = 1) and outputs nothing.
    //   Writing 0 clears SLEEP and selects the internal clock.
    bus->write_register(LIS3DH_PWR_MGMT_1, 0x00);

    // ACCEL_CONFIG = 0x18:
    //   ...1 1... = bits 4:3 (ACCEL_FS_SEL) = 11 -> +/-16 g
    //   +/-16 g -> 2048 counts per g. Needed so drops and impacts don't clip
    //   at the top of the range (+/-2 g would max out at 2 g).
    bus->write_register(LIS3DH_ACCEL_CONFIG, 0x18);
}

void LIS3DH_ReadXYZ(const LIS3DH_Bus *bus, int16_t *x, int16_t *y, int16_t *z) //Configured for MPU6500 
{
    uint8_t data[6];
    int16_t raw_x, raw_y, raw_z;

    // Read all 6 data registers (0x3B-0x40) at once:
    // X high, X low, Y high, Y low, Z high, Z low.
    bus->read_registers(LIS3DH_OUT_X_L, data, 6);

    // The MPU6500 sends the HIGH byte first ("big-endian"), the opposite of
    // the LIS3DH. So the FIRST byte is shifted up 8 bits:
    //     data[0] = 0x08, data[1] = 0x00  ->  0x0800 = 2048 = 1 g
    // The (int16_t) cast keeps negative readings negative (two's complement).
    // All 16 bits are the reading, so there is no "/ 16" like the LIS3DH.
    raw_x = (int16_t)((data[0] << 8) | data[1]);
    raw_y = (int16_t)((data[2] << 8) | data[3]);
    raw_z = (int16_t)((data[4] << 8) | data[5]);

    // Convert counts to mg: 1 g = 2048 counts at +/-16 g, so
    //     mg = counts * 1000 / 2048
    // Done in 32 bits so counts * 1000 can't overflow a 16-bit number.
    // The largest result, 16,000 mg, still fits back in an int16_t.
    *x = (int16_t)(((int32_t)raw_x * 1000) / 2048);
    *y = (int16_t)(((int32_t)raw_y * 1000) / 2048);
    *z = (int16_t)(((int32_t)raw_z * 1000) / 2048);
}
