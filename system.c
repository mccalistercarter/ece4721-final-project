// Main system file responsible for all hardware initialization
// All system governing functions should be in here

#include "system.h"
#include <stdint.h>
#include <stdbool.h>

// TivaWare libraries, more will be included as necessary
#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/systick.h"
#include "driverlib/interrupt.h"

// 16 MHz System Clock
#define SYSTEM_CLOCK_HZ 16000000

// Define a 1ms SysTick clock for now to be used (may be changed)
#define SYSTICK_FREQUENCY 1000

// Variable to be used as millisecond counter
static volatile uint32_t system_tick = 0;

// SysTick handler simply increments the variable
void SysTick_Handler(void)
{
	system_tick++;
}

void System_Init(void)
{
		// Configure the system clock to run at 16 MHz
		SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC | SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);
	
		// Enable GPIO Port F for use of onboard LEDs
		SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
		while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF)) {}
		
		// Configure PF1, PF2, PF3 as outputs
		GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);
		
		// Configure SysTick to generate 1ms interrupts using the defines above
		SysTickPeriodSet(SYSTEM_CLOCK_HZ / SYSTICK_FREQUENCY);
		
		SysTickIntEnable();
		SysTickEnable();
		
		// Enable global interrupts for SysTick as well as external interrupts for future use
		IntMasterEnable();
		
		// Use the Green LED to indicate succesful system intialization for debugging and verification
		// GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, GPIO_PIN_3);
}

// Small function to return millisecond count as needed, will be used in later scheduling tasks
uint32_t System_GetTickCount(void)
{
		return system_tick;
}

// Main system logic (this is a simpler version pre-integration)
// Check each of the sensor's flags and on only a new bad reading is it logged and alerted

#define LOG_SIZE			10
#define	EVENT_TEMP		1
#define EVENT_ACCEL		2

// This is a simple debug LED standing in for Bluetoooth alerts
#define BLUE_LED GPIO_PIN_2

// Placeholders to practice simulated sensors: change these in the watch window
// Will be removed once the real subsystems are integrated
volatile bool sim_temperature_bad	= false;
volatile int32_t sim_temperature = 0;
volatile bool sim_accelerometer_bad = false;
volatile int32_t sim_accel = 0;

// Remember if bad readings were reported, so only one event is logged at a time
static bool temp_reported = false;
static bool accel_reported = false;

// Simple log in RAM, the entry number is spread across three arrays
volatile uint32_t log_type[LOG_SIZE];
volatile uint32_t log_time[LOG_SIZE];
volatile int32_t log_value[LOG_SIZE];
volatile uint32_t log_count= 0;

// Most recent event, easy to watch in the debugger
volatile uint32_t last_event_type = 0;
volatile uint32_t last_event_time = 0;
volatile int32_t last_event_value = 0;

// Log the event and raise the alert
static void Report_Event(uint32_t type, int32_t value)
{
	last_event_type = type;
	last_event_time = System_GetTickCount();
	last_event_value = value;
	
	if (log_count < LOG_SIZE)
	{
		log_type[log_count] = last_event_type;
		log_time[log_count] = last_event_time;
		log_value[log_count] = value;
		log_count++;
	}
	
	// Placeholder for the Bluetooth alert, right now it is just a Blue LED
}

// Called by the scheduler, checks both of the flags
void MainSystem_Update(void)
{
	// Placeholder: replace with real subsystem calls later
	// Example: accel_bad = !Accelerometer_GetStatus();
	
	if (sim_accelerometer_bad)
	{
		if (!accel_reported)
		{
			Report_Event(EVENT_ACCEL, sim_accel);
			accel_reported = true;
		}
	}
	else
	{
		accel_reported = false;		// Back to normal, the next reading is a new event
	}
	
	if (sim_temperature_bad)
	{
		if (!temp_reported)
		{
			Report_Event(EVENT_TEMP, sim_temperature);
			temp_reported = true;
		}
	}
	else
	{
		temp_reported = false;
	}
	
	// Debug: Blue LED is on while at least one sensor is reporting bad
	if (sim_accelerometer_bad || sim_temperature_bad)
	{
		GPIOPinWrite(GPIO_PORTF_BASE, BLUE_LED, BLUE_LED);
	}
	else
	{
		GPIOPinWrite(GPIO_PORTF_BASE, BLUE_LED, 0);
	}
	
}