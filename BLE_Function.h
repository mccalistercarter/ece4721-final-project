#ifndef BLE_Function
#define BLE_Function
// Functions pulled from ECE 4721 Bluetooth demo are called out

#include <stdint.h>
#include "FlashMem.h"

void BT_Init(void);												//ECE 4721 Bluetooth demo
void BT_TX_Byte(uint8_t c);								//ECE 4721 Bluetooth demo
void BT_TX_String(const char *s);					//ECE 4721 Bluetooth demo
uint32_t BT_RX_Available(void);						//ECE 4721 Bluetooth demo
uint8_t BT_RX_Read(void);									//ECE 4721 Bluetooth demo
void BT_Post_Log(uint32_t timestamp, uint32_t value, const char *msg);
void BT_IntHandler(void);									//ECE 4721 Bluetooth demo
void UART1_Handler(void);									//ECE 4721 Bluetooth demo
void delay_ms(uint32_t ms);								//ECE 4721 Bluetooth demo
void BT_Flush(void);											//ECE 4721 Bluetooth demo
void BT_Config(const char *name);					//ECE 4721 Bluetooth demo
int BT_Talk(char c);
void read_logs(void);
void BT_Incoming_Messages(void);
void init(void);													//ECE 4721 Bluetooth demo

// The name the module shows up as in the Bluefruit Connect app.
#define BT_NAME "Package_Monitor"

#endif