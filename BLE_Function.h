#ifndef BLE_Function
#define BLE_Function

#include <stdint.h>
#include "FlashMem.h"

void BT_Init(void);
void BT_TX_Byte(uint8_t c);
void BT_TX_String(const char *s);
uint32_t BT_RX_Available(void);
uint8_t BT_RX_Read(void);
void BT_Post_Log(uint32_t timestamp, uint32_t value, const char *msg);
void BT_IntHandler(void);
void UART1_Handler(void);
void delay_ms(uint32_t ms);
void BT_Flush(void);
void BT_Config(const char *name);
int BT_Talk(char c);
void read_logs(void);
void BT_Incoming_Messages(void);
void init(void);

// The name the module shows up as in the Bluefruit Connect app.
#define BT_NAME "Package_Monitor"

#endif