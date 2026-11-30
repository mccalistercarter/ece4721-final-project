// Wireless Cold-Chain and Package Integrity Transity Monitor
// Entrypoint for all subsystem files

#include <stdint.h>
#include <stdbool.h>

#include "FlashMem.h"
#include "BLE_Function.h"
#include "system.h"
#include "scheduler.h"
#include "log.h"
#include "accelerometer.h"
#include "temp_sensor.h"

// Other subsystem headers will be called here as well

int main(void) 
{
	// Temperature intialized first because of an issue we had with ADC and the clock enable
	Temperature_Init();
	
	// Initialize hardware
	System_Init();
	
	// Bluetooth initialization
	init();

	// I2C0 + MPU6500 accelerometer initialization at ±16 g
	Accelerometer_Init();
	
	// Initialize the scheduler
	Scheduler_Init();
	
	// Main application loop, should stay relatively simple with just the Scheduler running consistently
	while (1) 
	{
		// Scheduler is demonstrated to be running by the blinking red LED onboard
		Scheduler_Run();
	}
}
