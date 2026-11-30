// temp_sensor.h
#ifndef TEMP_SENSOR_H
#define TEMP_SENSOR_H

#include <stdint.h>

//---TEMPERATURE STATES---//
#define STATE_OK     0
#define STATE_COLD   1
#define STATE_HOT    2

// Function Prototypes
void Temperature_Init(void);
void Temperature_Sample(void);

//---SIGNALS---//
extern volatile uint32_t g_temp_state;    // current state (STATE_OK / STATE_COLD / STATE_HOT)
extern volatile uint32_t g_alertflag;     // 1 when state enters STATE_COLD or STATE_HOT
extern volatile uint32_t g_alertstate;    // which state raised the flag
extern volatile uint32_t g_alertcount;    // total alerts raised

//---TEMP READINGS---//
extern volatile float g_temp_c;           // temperature in celsius
extern volatile float g_temp_f;           // temperature in fahrenheit

#endif