// FlashMem.C
// To write/erase logs in flash memory
// Uses an index number to keep track of where in memory to write to
// Currently handles full memory by not writing until erased

#include "FlashMem.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "inc/hw_types.h"
#include "driverlib/flash.h"

static uint32_t logNext = 0; //initial index value pointing to the log


//Log defines are located in FlashMem header
bool is_empty(const LogData *data) //Using pointer to only pass address rather than whole struct
{
	//Check whether there is actual log data. Return true if not.
	return(data->timestamp == No_Log);
}


//function to find where the next log should be placed. This should be run on startup.
void update_log_address(void)
{
	const LogData *Logs = (const LogData *)FLASH_Address; //Pointer to the array of logs in memory
	
	
	for(uint32_t i=0; i<Max_Logs; i++)
	{
				const LogData *current = &Logs[i];
				
				//Check if empty location
				if(is_empty(current))
				{
					logNext = i;
					return;
				}
	}
	//logNext = 0;		//Option for memory wrap around on reset, but will need to push into more than one sector of memory and update logic
}



int32_t WriteLogs(uint32_t timestamp, uint32_t value, const char *msg)
{
	LogData log;
	memset(&log, 0xFF, sizeof(log));
	log.timestamp = timestamp;
	log.value = value;
	
	if(msg != NULL)
	{
		strncpy(log.message, msg, Msg_Len-1);
		log.message[Msg_Len-1] = '\0';					//adding terminal value for now since the messages passed will be different and may change later.
	}
	else
	{
		log.message[0] = '\0';
	}
	
	uint32_t byteSize = ((sizeof(log) + 3U)/4U) * 4U;
	//Using Tivaware flash functions. If they return a nonzero number then there is a failure.
	//main or location returned to should retry if a failure happens
	if(logNext >= Max_Logs)
	{
		//logNext = 0;		//Option for memory wrap around on reset, but will need to push into more than one sector of memory and update logic
		return -2; //logs are full
	}
	
	uint32_t log_address = FLASH_Address + (logNext * sizeof(LogData));
	
	if(FlashProgram((uint32_t *)&log, log_address, byteSize) != 0) //Test for failure and write log.
	{
		return -1;											//Flash Program failed. So log was not entered.
	}
	logNext++;
	
	return 0;
	
}

int32_t EraseLogs(void) //Flash erase only needs one call for 1kb
{
	if(FlashErase(FLASH_Address) != 0) {
		return 	-1;											//Flash Erase failed. So data may be bad if this is the case.
	}
	logNext = 0; //update address index after all logs are erased
	return 0;
}
