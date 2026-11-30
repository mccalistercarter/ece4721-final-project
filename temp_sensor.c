/*
 * Filename: adc_sensor_demo.c CHANGED FOR THERMISTOR SENSOR (everything applies but just with a new sensor)
 *
 * Description: Lecture 10 (ADC & Sampling) live demo. Reads one analog sensor on
 *  AIN0 (PE3) with ADC0, sample sequencer 3, SOFTWARE-triggered - the lecture's
 *  "read the pot, report counts and voltage" example. The 12-bit result and its
 *  millivolt value are left in globals for the debugger, and the on-board RED LED
 *  (PF1) turns on above mid-scale so the reading is visible without a display
 *  (cover the light sensor / turn the pot and the LED flips).
 *
 *  SENSOR (from the kit): any ANALOG-OUT module works - photoresistor/light
 *  module, the analog temperature (thermistor) module, the sound module's AO pin,
 *  or a rotary potentiometer. Wire:  sensor AO -> PE3,  sensor GND -> board GND.
 *
 *  !! POWER THE SENSOR FROM 3.3 V, NOT 5 V !!  The ADC input maximum is VDDA =
 *  3.3 V and the analog pins are NOT 5 V tolerant. Powering the module from 3.3 V
 *  keeps its analog output inside 0-3.3 V so it can never over-drive the pin.
 *
 *  CLOCK: runs at the ~16 MHz default (no PLL). The ADC meets its >=16 MHz clock
 *  requirement at this setting, so no extra clock setup is needed.
 *
 *  Count -> voltage:  V = count/4095 * 3.3 V   (LSB ~= 0.81 mV).  This demo is
 *  software-triggered; Lab 4 extends it to TIMER-triggered sampling + averaging.
 *
 *  Datasheet page numbers for every register address are given in the #defines.
 */
 
/*
 * For this specific Thermistor demo, we need to take values of the thermistor itself 
 * and do some ADC math to get the thermistors resistance, then followed by temperature math
 * to get the temperature from the resistance in both C and F
 */


#include <stdint.h>
#include <stdbool.h>
#include <math.h>       // logf() for temp math
#include "inc/hw_memmap.h"
#include "inc/hw_ints.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/adc.h"
#include "driverlib/timer.h"
#include "driverlib/interrupt.h"

#include "temp_sensor.h"

//================  THERMISTOR PARAMETERS  ================//
#define R_FIXED      10000.0f    // series resistor (top of divider), ohms
#define R0           10000.0f    // thermistor resistance at 25 C (assumed, unmarked part)
#define B_COEF       3977.0f     // Beta (assumed, unmarked part)
#define T0_K         298.15f     // 25 C in kelvin
#define ADC_MAX      4095.0f     // 12-bit ADC 

#define TEMP_ALERT_HIGH 	75.0f       // LED higher threshold [NEW - replaces demo's count >= 2048]
#define TEMP_ALERT_LOW 		65.0f		// LED lower threshold
#define N_SAMPLES    		16          // readings averaged per update [noise filtering]

#define BUFFER_VAL      	0.25f

#define ADC_SEQ		 3			 // sampler sequencer 3
#define VREF_MV      3300UL      //reference voltage in millivolts

//---Inspect in the debugger---//
volatile uint32_t g_adc;      		// raw 12-bit count, 0..4095
volatile uint32_t g_mv;       		// converted millivolts, 0..3300
volatile float g_rt;               	// thermistor resistance, ohms
volatile float g_temp_c;           	// temperature, C
volatile float g_temp_f;           	// temperature, F

volatile uint32_t g_alertflag = 0;
volatile uint32_t g_alertcount = 0;
volatile uint32_t g_temp_state = STATE_OK;

uint32_t g_prev_state = STATE_OK;
volatile uint32_t g_alertstate = STATE_OK;

void Temperature_Init(void);
uint32_t ADC0_Read(void);
uint32_t TEMP_Update(void);
void TEMP_State(void); 

void Temperature_Sample(void)
{
    if (TEMP_Update())
    {
        TEMP_State();

        if (g_temp_state != g_prev_state)
        {
            g_prev_state = g_temp_state;

            if (g_temp_state != STATE_OK)
            {
                g_alertstate = g_temp_state;
                g_alertflag = 1;
                g_alertcount++;
            }
        }
    }
}

void Temperature_Init(void)
{
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    SysCtlPeripheralReset(SYSCTL_PERIPH_ADC0);
		SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
		SysCtlDelay(100000);
		ADCClockConfigSet(ADC0_BASE, ADC_CLOCK_SRC_PIOSC | ADC_CLOCK_RATE_FULL, 1);
	
		uint32_t t = 100000;
		while (!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0) && t--) { }
		if (t == 0) { return; }   // ADC not ready, skip setup

    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_3);

    ADCSequenceDisable(ADC0_BASE, ADC_SEQ);
    ADCSequenceConfigure(ADC0_BASE, ADC_SEQ, ADC_TRIGGER_PROCESSOR, 0);
    ADCSequenceStepConfigure(ADC0_BASE, ADC_SEQ, 0, ADC_CTL_CH0 | ADC_CTL_IE | ADC_CTL_END);
    ADCSequenceEnable(ADC0_BASE, ADC_SEQ);
    ADCIntClear(ADC0_BASE, ADC_SEQ);
}

//---Software-trigger one conversion and return the 12-bit result---//
uint32_t ADC0_Read(void) // [adc_sensor_demo.c] but with tivware api
{
    uint32_t result;
	
    ADCProcessorTrigger(ADC0_BASE, ADC_SEQ);                  	// start a conversion
    while (!ADCIntStatus(ADC0_BASE, ADC_SEQ, false)) { }    	// wait for INR3 (conversion complete)
    ADCIntClear(ADC0_BASE, ADC_SEQ);                     		// clear the INR3 flag// read the 12-bit sample from the FIFO
    ADCSequenceDataGet(ADC0_BASE, ADC_SEQ, &result);         	// read the 12-bit sample from the FIFO
    return result & 0XFFF; // from result = ADC0_SSFIFO3 & 0xFFF;
}

void TEMP_State(void)
{
    if (g_temp_state == STATE_HOT)
    {
        if (g_temp_f < TEMP_ALERT_HIGH - BUFFER_VAL)    // must cool below buffer to leave hot state
        {
            g_temp_state = STATE_OK;
        }
    }
    else if (g_temp_state == STATE_COLD)
    {
        if (g_temp_f > TEMP_ALERT_LOW + BUFFER_VAL)     // must warm above buffer to leave cold state
        {
            g_temp_state = STATE_OK;
        }
    }
    else
    {
        if (g_temp_f >= TEMP_ALERT_HIGH)
        {
            g_temp_state = STATE_HOT;			// too hot
        }
        else if (g_temp_f <= TEMP_ALERT_LOW)
        {
            g_temp_state = STATE_COLD;			// too cold
        }
    }
}

uint32_t TEMP_Update(void)	// moved from main()
{
	uint32_t sum, i;
	sum = 0;
	for (i = 0; i < N_SAMPLES; i++) { 
			sum += ADC0_Read();		// The purpose of this loop is to smooth out the ADC reading from the sensor to get an average in case their is electrical noise
		}
				
    g_adc = sum / N_SAMPLES;
    g_mv  = (g_adc * VREF_MV) / 4095UL;          // [adc_sensor_demo.c]

    //---Count -> resistance -> temperature ---//
    if (g_adc > 0 && g_adc < 4095)               // 0 = shorted, 4095 = open/unplugged
    {
        g_rt     = R_FIXED * (float)g_adc / (ADC_MAX - (float)g_adc);             // Calculates Thermistor resistance based on voltage divider equation (rearranged for resistance, but with ADC values)
        g_temp_c = 1.0f / (logf(g_rt / R0) / B_COEF + 1.0f / T0_K) - 273.15f;
        g_temp_f = g_temp_c * 1.8f + 32.0f;
		return 1;								// a good reading
    }
	return 0;									// a bad reading
}