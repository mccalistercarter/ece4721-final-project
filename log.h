// Log module header file
// Stores finished events and reads them back, the main system doesn't care where they are stored

#ifndef LOG_H
#define LOG_H

#include <stdint.h>
#include <stdbool.h>

// Use a struct to store and define the values
typedef struct
{
	uint32_t type;
	uint32_t time;
	int32_t value;
} LogEntry;

void Log_Init(void);
bool Log_Add(uint32_t type, uint32_t time, int32_t value);	// If the log is already full returns false
uint32_t Log_GetCount(void);
bool Log_Read(uint32_t index, LogEntry *entry);							// Index 0 is the oldest (first) entry

#endif