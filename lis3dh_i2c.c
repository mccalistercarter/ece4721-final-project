// lis3dh_i2c.c - I2C bus for the LIS3DH driver (CODE EDITED FROM IN CLASS DEMO)
// Only new changes are the address for the MPU6500 -> 0x68
// Deleted reg | 0x80 auto increment line as the MPU6500 has it built in
// Kept most comments as they are useful explanation
//
// I2C0: PB2 = SCL, PB3 = SDA, 100 kHz.  The LIS3DH's address is 0x18 (SDO
// left unconnected).  The pull-up resistors are on the Adafruit board.
//
// How I2C works, in short:
// - Two wires: SCL (clock, driven by the LaunchPad, the "master") and SDA
//   (data, driven by whichever side is talking).
// - Many devices can share the same two wires, so every transfer starts
//   with the address of the device we want.  Only that device answers.
// - Neither side ever drives a wire high.  They only pull it low or let go,
//   and the pull-up resistors bring it back high.  That's why the pull-ups
//   are needed, and why two devices can't fight over a wire.
// - After every byte, the side receiving it sends one more bit: ACK ("got
//   it") or NACK ("no"/"stop").  No ACK after the address means no device
//   with that address answered.
// - A transfer starts with START (SDA goes low while SCL is high) and ends
//   with STOP (SDA goes high while SCL is high).  Those two are the only
//   times SDA may change while SCL is high, so every device on the bus can
//   recognize them.

#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "driverlib/gpio.h"
#include "driverlib/i2c.h"
#include "driverlib/pin_map.h"
#include "driverlib/rom.h"
#include "driverlib/sysctl.h"
#include "lis3dh_i2c.h"

// The sensor's 7-bit I2C address.  On the wire it's sent shifted left one
// bit, with the read/write bit added at the bottom: 0x30 = write, 0x31 =
// read.  TivaWare adds that bit for us, so we always give it 0x18.
#define LIS3DH_ADDRESS 0x68

void I2C_Bus_Init(void)
{
    // Every peripheral (GPIO port, I2C module...) is switched off at reset
    // to save power.  It must be turned on before any of its registers can
    // be used.
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_I2C0);

    // Each pin can do several jobs.  Choose I2C0 for PB2 and PB3...
    GPIOPinConfigure(GPIO_PB2_I2C0SCL);
    GPIOPinConfigure(GPIO_PB3_I2C0SDA);

    // ...and set up the pins electrically for I2C.  SDA is "open drain":
    // the pin can only pull low or let go, as I2C needs.  SCL has its own
    // function because on the TM4C the I2C module handles the SCL pin
    // itself, and the datasheet says not to make SCL open drain.
    ROM_GPIOPinTypeI2CSCL(GPIO_PORTB_BASE, GPIO_PIN_2);
    ROM_GPIOPinTypeI2C(GPIO_PORTB_BASE, GPIO_PIN_3);

    // Turn on I2C0 as a master.  It needs the system clock speed to work out
    // the bus speed.  false = 100 kHz (true would be 400 kHz).
    ROM_I2CMasterInitExpClk(I2C0_BASE, ROM_SysCtlClockGet(), false);
}

// Start one step of a transfer and wait for it to finish.  Returns false if
// the sensor didn't ACK (it isn't there, or the address is wrong).
//
// "static" means this function can only be used inside this file.
//
// The I2C0 module does the bit-by-bit work on its own.  We just tell it
// what to do next ("command"), and it runs the wires while the CPU waits.
// The commands are combinations of:
//   START  send a START (or a "repeated START" if we already have the bus)
//          and then the address
//   RUN    send or receive one byte
//   ACK    when receiving, ACK the byte so the sensor sends another
//   STOP   send a STOP afterwards, freeing the bus
// I2C_MASTER_CMD_BURST_SEND_START, for example, is START + RUN: START,
// address, one byte, and keep the bus (no STOP).
static bool I2C_Step(uint32_t command)
{
    // This only *starts* the step.  The I2C module then runs the wires by
    // itself, which is slow for the CPU: one byte plus its ACK is 9 bits,
    // 90 us at 100 kHz, about 1,440 CPU clocks at 16 MHz.  While the step
    // runs, the module's BUSY flag is on.
    ROM_I2CMasterControl(I2C0_BASE, command);

    // The two loops below have empty bodies: they just keep checking until
    // the condition changes ("polling", or "busy-waiting").

    // Loop 1: wait for BUSY to turn ON.  It doesn't turn on right away after
    // the command, it takes a few clocks.  Without this loop, loop 2's first
    // check could happen before BUSY is on, see "not busy", and return
    // before the step has even started.  We'd then read old data, or start
    // the next step on top of this one.  (A known TM4C behavior, and a hard
    // bug to find, since it only happens some of the time.)
    // This can't wait forever: each check takes a few clocks and a step
    // takes about 1,440, so we can't miss BUSY being on.
    while(!ROM_I2CMasterBusy(I2C0_BASE))
    {
    }

    // Loop 2: wait for BUSY to turn OFF.  The step is finished: the byte has
    // gone out (or come in), and we know whether the sensor ACKed.
    while(ROM_I2CMasterBusy(I2C0_BASE))
    {
    }

    // NOTE: real code should give these loops a timeout, which we left out
    // to keep the example simple.  If the bus gets stuck (SDA or SCL held
    // low by a confused device or a wiring problem, or no pull-up resistors
    // so the wires never go high), the step never finishes and the program
    // waits here forever.  A timeout would count the checks, give up after
    // a few milliseconds' worth, and return an error.  (A missing sensor
    // with the bus working is fine: that's just a NACK, reported below.)
    // SPI doesn't have this problem: the master makes the clock and nothing
    // can hold it up, so every SPI byte always finishes.

    // Did the sensor ACK?
    return ROM_I2CMasterErr(I2C0_BASE) == I2C_MASTER_ERR_NONE;
}

// Read "count" registers in a row, starting at "reg":
//   START, address + write, reg,
//   repeated START, address + read, data, data, ... (NACK the last), STOP
//
// Reading takes two parts.  First we *write* the register number, so the
// sensor knows where to start.  Then, without letting go of the bus (a
// "repeated START" instead of STOP + START), we switch to reading and the
// sensor sends the data.
static void I2C_ReadRegisters(uint8_t reg, uint8_t *data, uint32_t count)
{
    uint32_t i;

				/*
					// To read more than one register, set the top bit of the register | THIS IS NOT NEEDED WITH THE MPU6500 ACCEL 
					// number; the sensor then moves to the next register after each byte.
					if(count > 1)
					{
							reg = reg | 0x80;
					}
				*/
	
	
    // Part 1: send the register number.
    // SlaveAddrSet(..., false) = the next transfer is a write.
    ROM_I2CMasterSlaveAddrSet(I2C0_BASE, LIS3DH_ADDRESS, false);
    ROM_I2CMasterDataPut(I2C0_BASE, reg);   // the byte to send
    if(!I2C_Step(I2C_MASTER_CMD_BURST_SEND_START))
    {
        // No ACK: nobody answered.  Send a STOP to free the bus, and return
        // zeros so the caller doesn't get leftover garbage.
        ROM_I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
        for(i = 0; i < count; i++)
        {
            data[i] = 0;
        }
        return;
    }

    // Part 2: read.  SlaveAddrSet(..., true) = the next transfer is a read.
    ROM_I2CMasterSlaveAddrSet(I2C0_BASE, LIS3DH_ADDRESS, true);

    // The master ACKs each byte it wants more after, and NACKs the last one.
    // The NACK tells the sensor to stop sending.

    if(count == 1)
    {
        // One byte: repeated START, address + read, byte, NACK, STOP.
        I2C_Step(I2C_MASTER_CMD_SINGLE_RECEIVE);
        data[0] = ROM_I2CMasterDataGet(I2C0_BASE);  // the byte received
        return;
    }

    // Several bytes: the first step starts the read, the middle ones ACK and
    // keep going, the last one NACKs and sends STOP.
    for(i = 0; i < count; i++)
    {
        if(i == 0)
        {
            I2C_Step(I2C_MASTER_CMD_BURST_RECEIVE_START);   // repeated START, address, byte, ACK
        }
        else if(i == count - 1)
        {
            I2C_Step(I2C_MASTER_CMD_BURST_RECEIVE_FINISH);  // last byte, NACK, STOP
        }
        else
        {
            I2C_Step(I2C_MASTER_CMD_BURST_RECEIVE_CONT);    // next byte, ACK
        }
        data[i] = ROM_I2CMasterDataGet(I2C0_BASE);
    }
}

// Write one register:
//   START, address + write, reg, value, STOP
//
// The first byte after the address is always the register number; the
// sensor stores the next byte in that register.
static void I2C_WriteRegister(uint8_t reg, uint8_t value)
{
    ROM_I2CMasterSlaveAddrSet(I2C0_BASE, LIS3DH_ADDRESS, false);

    // START, address, register number (keep the bus).
    ROM_I2CMasterDataPut(I2C0_BASE, reg);
    if(!I2C_Step(I2C_MASTER_CMD_BURST_SEND_START))
    {
        ROM_I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
        return;
    }

    // The value, then STOP.
    ROM_I2CMasterDataPut(I2C0_BASE, value);
    I2C_Step(I2C_MASTER_CMD_BURST_SEND_FINISH);
}

// The bus that main.c passes to the LIS3DH driver: a name for printing, and
// the two functions above.  The driver calls them through this struct, so
// it never needs to know it's talking over I2C.
const LIS3DH_Bus i2c_bus = { "I2C", I2C_ReadRegisters, I2C_WriteRegister };
