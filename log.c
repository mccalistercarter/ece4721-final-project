// Log module responsible for storing and reading events
// Currently a simple RAM log that will be swapped to flash memory later

#include <stdint.h>
#include <stdbool.h>

#include "log.h"

#define LOG_SIZE 	10

// Simple log in RAM, the entry number is spread across three arrays
volatile uint32_t log_type[LOG_SIZE];
volatile uint32_t log_time[LOG_SIZE];
volatile int32_t log_value[LOG_SIZE];
volatile uint32_t log_count = 0;

void Log_Init(void)
{
	log_count = 0;
}

bool Log_Add(uint32_t type, uint32_t time, int32_t value)
{
	if (log_count >= LOG_SIZE)
	{
		return false;
	}
	
	log_type[log_count] = type;
	log_time[log_count] = time;
	log_value[log_count] = value;
	log_count++;
	return true;
}

uint32_t Log_GetCount(void)
{
	return log_count;
}

bool Log_Read(uint32_t index, LogEntry *entry)
{
	if (index >= log_count)
	{
		return false;
	}
	
	// Update the struct
	entry->type = log_type[index];
	entry->time = log_time[index];
	entry->value = log_value[index];
	return true;
}