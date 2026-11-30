#ifndef FlashMem
#define FlashMem

#include <stdint.h>
#include <stdbool.h>

//Address value should be fine, but it can be adjusted based on the actual build size (it's 4kb before the top)
#define FLASH_Address			0x0003F000U
#define Log_Space		1024U													//Size of total log space
#define No_Log			0xFFFFFFFFU 									//empty log value
#define Max_Logs		(Log_Space / sizeof(LogData)) //max amount of structs that fit in log space
#define Msg_Len						16											//This must remain a multiple of 4 for WriteLogs to function
//4 byte timestamp + value + msg length gives total bytes per message. For 16, it's 4+4+16 = 24. 
//For 1kb log memory: 1024/24 = 42 logs


typedef struct
{
	uint32_t timestamp;
	uint32_t value;
	char		 message[Msg_Len];
} LogData;

int32_t WriteLogs(uint32_t timestamp, uint32_t value, const char *msg);
int32_t EraseLogs(void);
bool is_empty(const LogData *data);
void update_log_address(void);

#endif