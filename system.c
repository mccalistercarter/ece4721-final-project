// Main system file responsible for all hardware initialization
// All system governing functions should be in here

#include "BLE_Function.h"
#include "FlashMem.h"
#include "system.h"
#include "log.h"
#include "acceleromter.h"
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
}

// Small function to return millisecond count as needed, will be used in later scheduling tasks
uint32_t System_GetTickCount(void)
{
		return system_tick;
}

// Main system logic (this is a simpler version pre-integration)
// Check each of the sensor's flags and on only a new bad reading is it logged and alerted
#define	EVENT_TEMP_HOT		1
#define EVENT_ACCEL				2
#define EVENT_TEMP_COLD		3

// Placeholder temperature limits in degrees C, will come from the temperature subsystem most likely
#define TEMP_HIGH_LIMIT 	8
#define TEMP_LOW_LIMIT		2

// This is a simple debug LED standing in for Bluetoooth alerts
#define BLUE_LED GPIO_PIN_2

// Placeholders to practice simulated sensors: change these in the watch window
// Will be removed once the real subsystems are integrated
volatile bool sim_temperature_bad	= false;
volatile int32_t sim_temperature = 0;


// Event tracking
// Active means a flag is currently high and en event is active
static bool temp_active = false;
static int32_t temp_max = 0;
static int32_t temp_min = 0;

static bool accel_active = false;
static int32_t accel_peak = 0;

// Most recent event, made to be easier to watch in the debugger
volatile uint32_t last_event_type = 0;
volatile uint32_t last_event_time = 0;
volatile int32_t last_event_value = 0;

// Log the finished event and raise the alert
static void Report_Event(uint32_t type, int32_t value)
{
	// Call a message variable
	char *message;
	
	last_event_type = type;
	last_event_time = (System_GetTickCount() / 1000);
	last_event_value = value;
	
	// Create a message based on the inputs
	if (type == 1) {
		message = "Too hot";
	} else if (type == 2) {
		message = "Accelerometer";
	} else if (type == 3) {
		message = "Too cold";
	}
	
	// The log module decides where everything is stored, full log is currently ignored
	WriteLogs(last_event_time, message);
	
	// Placeholder for the Bluetooth alert, right now it is just a Blue LED
	BT_Post_Log(value, message);
}

// Called by the scheduler, checks both of the flags
void MainSystem_Update(void)
{
	int32_t strength;
	bool accel_bad;

	// Accelerometer: peak is the strongest impact seen while the flag is high
	if (sim_accelerometer_bad)
	{
		strength = Absolute(sim_accel);
		
	// Accelerometer: read the latched impact flag, then clear it so the next
	// 50 ms window starts fresh. The peak must be read BEFORE clearing.
	accel_bad = Accelerometer_ImpactDetected();
	if (accel_bad)
	{
		strength = Accelerometer_GetPeakMg();   // strongest hit this window, in mg
		Accelerometer_ClearImpact();
	}

	// Peak is the strongest impact seen while impacts keep happening
	if (accel_bad)
	{
		if (!accel_active)
		{
			// Create a new event
			accel_active = true;
			accel_peak = strength;
			BT_Post_Log(last_event_time, "Accelerometer Event Started");
		}
		else if (strength > accel_peak)
		{
			// Same event but with a stronger impact
			accel_peak = strength;
		}
	}
	else if (accel_active)
	{
		// A full window with no new impact means the event is over
		Report_Event(EVENT_ACCEL, accel_peak);
		accel_active = false;
	}
		
//////////////////////////////////////////////////////////////////////////////
		
	// Temperature: track both the high and low while the flag is high
	if (sim_temperature_bad)
	{
		if (!temp_active)
		{
			// New event
			temp_active = true;
			temp_max = sim_temperature;
			temp_min = sim_temperature;
			BT_Post_Log(last_event_time, "Temperature Event Started");
		}
		else
		{
			// Same event, keep the extremes
			if (sim_temperature > temp_max)
			{
				temp_max = sim_temperature;
			}
			if (sim_temperature < temp_min)
			{
				temp_min = sim_temperature;
			}
		}
	}
	else if (temp_active)
	{
		// The flag dropped meaning the event is over, log whichever limit was crossed
		if (temp_max > TEMP_HIGH_LIMIT)
		{
			Report_Event(EVENT_TEMP_HOT, temp_max);
		}
		if (temp_min < TEMP_LOW_LIMIT)
		{
			Report_Event(EVENT_TEMP_COLD, temp_min);
		}
		temp_active = false;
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
