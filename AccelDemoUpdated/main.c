// main.c - accelerometer_spi_i2c_example project -> CHANGED FOR MPU6500 | Removed lis3dh_spi.h and anything related JUST USING I2C
//
// Two identical LIS3DH accelerometers: one on I2C (I2C0), one on SPI (SSI0).
// See WIRING.md for the connections.
//
// The same driver (lis3dh.c) runs both sensors.  Only the bus code is
// different: lis3dh_i2c.c for one, lis3dh_spi.c for the other.
//
// About 8 times a second, this program reads X, Y and Z from both sensors
// and shows them, in mg (1000 mg = 1 g), as numbers and bar graphs, with how
// long each read took.  Lying flat on a desk, a sensor should show about
// X = 0, Y = 0, Z = +1000.
//
// UART0 is a debug console on the USB virtual serial port (115,200 8-N-1);
// use UARTprintf() to print to it.  Use a terminal that understands ANSI
// escape codes, like PuTTY: the screen is redrawn in place, not scrolled.

#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/rom.h"
#include "driverlib/sysctl.h"
#include "driverlib/systick.h"
#include "driverlib/uart.h"
#include "utils/uartstdio.h"
#include "lis3dh.h"
#include "lis3dh_i2c.h"

#define BAUD_RATE 115200        // set the terminal to the same speed
#define UPDATE_MS 50            // wait between screen updates

//*****************************************************************************
// Timing with SysTick.  SysTick is a 24-bit timer that counts down by one
// every clock (16 million times a second here), then starts over from the
// top.  Read it before and after something, and the difference is how many
// clocks it took.
//*****************************************************************************

#define SYSTICK_MAX 0x01000000      // 2^24: counts 0xFFFFFF down to 0

void Timer_Init(void)
{
    ROM_SysTickPeriodSet(SYSTICK_MAX);
    ROM_SysTickEnable();
}

// Clocks from "start" to "end" (two SysTick readings).  Works across one
// wrap-around, so up to about 1 second at 16 MHz.
//
// SysTick counts DOWN, so it's start - end, not end - start:
//     start = 5000, end = 3500         ->  5000 - 3500 = 1500 clocks
// If the counter reached 0 and started over from 0xFFFFFF in between, the
// subtraction goes "below zero" and wraps around in the 32-bit number:
//     start = 100, end = 0xFFFF9C (-100 from the top)
//     100 - 0xFFFF9C = 0xFF0000C8 as a uint32_t
// SysTick is only 24 bits, so keep only the bottom 24 bits ("& 0xFFFFFF"):
//     0xFF0000C8 & 0xFFFFFF = 0xC8 = 200 clocks   (100 down to 0, then 100 more)
uint32_t Timer_Clocks(uint32_t start, uint32_t end)
{
    return (start - end) & (SYSTICK_MAX - 1);
}

//*****************************************************************************
// Screen.  Terminals like PuTTY treat ESC (0x1B, "\033" in C) followed by
// "[" as the start of a command instead of text to print:
//   ESC[2J    clear the screen
//   ESC[H     move the cursor to the top-left corner
//   ESC[K     erase from the cursor to the end of the line
//   ESC[?25l  hide the cursor (so it doesn't flicker around)
// Each update moves to the top-left and prints the whole screen again over
// the old one.  Every line ends with ESC[K, so if a line is shorter than last
// time, the old characters past its end are erased.
//*****************************************************************************

#define CLEAR_SCREEN "\033[2J"
#define CURSOR_HOME  "\033[H"
#define HIDE_CURSOR  "\033[?25l"
#define END_LINE     "\033[K\n"     // use instead of "\n"

// Bar graph: BAR_HALF characters each side of the center, each one
// MG_PER_CHAR.  20 x 100 mg = 2000 mg, the sensor's +/-2g range.
#define BAR_HALF    20
#define MG_PER_CHAR 800 //Changed to cover the 16G needed for dropping the box

// Print a bar graph for a value in mg, filling from the center:
//   -500 mg  [               #####|                    ]
//   +500 mg  [                    |#####               ]
void Print_Bar(int16_t mg)
{
    char bar[2 * BAR_HALF + 2];     // left + center + right + end of string
    int32_t fill = mg / MG_PER_CHAR;    // how many # (negative = left)
    int32_t i;

    if(fill > BAR_HALF)
    {
        fill = BAR_HALF;
    }
    if(fill < -BAR_HALF)
    {
        fill = -BAR_HALF;
    }

    for(i = 0; i < 2 * BAR_HALF + 1; i++)
    {
        bar[i] = ' ';
    }
    bar[BAR_HALF] = '|';            // the center: 0 mg
    for(i = 1; i <= fill; i++)
    {
        bar[BAR_HALF + i] = '#';    // positive: fill to the right
    }
    for(i = 1; i <= -fill; i++)
    {
        bar[BAR_HALF - i] = '#';    // negative: fill to the left
    }
    bar[2 * BAR_HALF + 1] = 0;

    UARTprintf("[%s]", bar);
}

//*****************************************************************************
// Program
//*****************************************************************************

// Wait about the given number of milliseconds.
// Each SysCtlDelay loop is 3 clocks.
void delay_ms(uint32_t ms)
{
    while(ms--)
    {
        ROM_SysCtlDelay(ROM_SysCtlClockGet() / 3000);
    }
}

// Read one sensor (timing the X/Y/Z read) and print its part of the screen:
//   I2C   WHO_AM_I = 0x33 (OK)    read took  1043 us
//     X    -12 mg  [                    |                    ]
//     Y    -20 mg  [                    |                    ]
//     Z   1004 mg  [                    |##########          ]
void Sensor_Show(const LIS3DH_Bus *bus)
{
    uint8_t id;
    int16_t x, y, z;
    uint32_t start, end, us;

    // WHO_AM_I is read every time, so a loose wire shows up right away.
    id = LIS3DH_ReadID(bus);

    start = ROM_SysTickValueGet();
    LIS3DH_ReadXYZ(bus, &x, &y, &z);
    end = ROM_SysTickValueGet();
    us = Timer_Clocks(start, end) / (ROM_SysCtlClockGet() / 1000000);

    UARTprintf("%s   WHO_AM_I = 0x%02x %s   read took %5u us" END_LINE,
               bus->name, id, (id == LIS3DH_ID) ? "(OK)   " : "(WRONG)", us);

    UARTprintf("  X  %5d mg  ", x);
    Print_Bar(x);
    UARTprintf(END_LINE);

    UARTprintf("  Y  %5d mg  ", y);
    Print_Bar(y);
    UARTprintf(END_LINE);

    UARTprintf("  Z  %5d mg  ", z);
    Print_Bar(z);
    UARTprintf(END_LINE);
}

// Set up the clock, the UART0 debug console, SysTick, both buses and both
// sensors.
void init(void)
{
    // Run directly from the 16 MHz crystal.
    ROM_SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC | SYSCTL_OSC_MAIN |
                       SYSCTL_XTAL_16MHZ);

    // Debug console: UART0 on GPIO A0/A1, BAUD_RATE 8-N-1, used by UARTprintf().
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    ROM_GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTStdioConfig(0, BAUD_RATE, ROM_SysCtlClockGet());

    Timer_Init();
    I2C_Bus_Init();


    // The LIS3DH needs a few ms after power-up before it answers.
    delay_ms(100); //The MPU6500 needs more than 10ms -> 100ms

    LIS3DH_Init(&i2c_bus);

}

int main(void)
{
    init();

    UARTprintf(CLEAR_SCREEN HIDE_CURSOR);

    while(1)
    {
        UARTprintf(CURSOR_HOME);
        UARTprintf("MPU6500 on I2C (100kHz), +/- 16g "
                   "each # = %d mg" END_LINE, MG_PER_CHAR);
        UARTprintf(END_LINE);

        Sensor_Show(&i2c_bus);

        delay_ms(UPDATE_MS);
    }
}
