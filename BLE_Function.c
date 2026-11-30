// BLE_Function.C
// Based on ECE 4721 Bluetooth demo
// Functions pulled from demo are commented in the header file

//
// Talks to an Adafruit Bluefruit LE UART Friend.  The module's mode
// switch must be on UART.  At startup the module is named BT_NAME;
// Keil uVision version: builds with Arm Compiler 6 (or 5).  The vector table
// and stack are in startup_keil.s.

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_gpio.h"
#include "inc/hw_ints.h"
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "driverlib/gpio.h"
#include "driverlib/interrupt.h"
#include "driverlib/pin_map.h"
#include "driverlib/rom.h"
#include "driverlib/sysctl.h"
#include "driverlib/uart.h"
#include "utils/uartstdio.h"
#include "string.h"
#include "FlashMem.h"
#include "BLE_Function.h"

//*****************************************************************************
// Bluetooth (UART1) - copy this section to use it in your own project, and
// put BT_IntHandler in the UART1 entry of the vector table in startup_keil.s.
//
// Receiving: data can arrive at any time, so the UART1 interrupt moves each
// received byte into rx_buffer.  main() takes bytes out whenever it is ready
// with BT_RX_Available() / BT_RX_Read().
//
// Sending: BT_TX_Byte() hands each byte straight to the UART, waiting if the
// UART is full.  At 9600 baud each byte takes about 1 ms to send.
//*****************************************************************************

// Must be a power of 2 so "& (SIZE - 1)" wraps the index around.
#define BT_RX_BUFFER_SIZE 128

// Received bytes.  The interrupt writes at rx_head; main reads at rx_tail.
// Each index has only one writer, so no extra protection is needed.
volatile uint8_t  rx_buffer[BT_RX_BUFFER_SIZE];
volatile uint32_t rx_head = 0;
volatile uint32_t rx_tail = 0;


// Set up UART1 (PB0/PB1, RTS/CTS on PC4/PC5, 9600 8-N-1) and its interrupt.
void BT_Init(void)
{
    // Enable UART1, GPIO B (Rx/Tx), and GPIO C (RTS/CTS).
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART1);
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOC);

    // Set GPIO B0 and B1 as UART1 Rx and Tx.
    GPIOPinConfigure(GPIO_PB0_U1RX);
    GPIOPinConfigure(GPIO_PB1_U1TX);
    ROM_GPIOPinTypeUART(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    // Set GPIO C4 and C5 as UART1 RTS and CTS.  PC4/PC5 can also be U1RX/U1TX,
    // so the RTS/CTS mappings must be selected explicitly.  Until PC4 drives
    // U1RTS, the module's CTS input floats high and it will not transmit.
    GPIOPinConfigure(GPIO_PC4_U1RTS);
    GPIOPinConfigure(GPIO_PC5_U1CTS);
    ROM_GPIOPinTypeUART(GPIO_PORTC_BASE, GPIO_PIN_4 | GPIO_PIN_5);

    // Enable RTS/CTS hardware flow control (no ROM version of this one).
    UARTFlowControlSet(UART1_BASE, UART_FLOWCONTROL_TX | UART_FLOWCONTROL_RX);

    // Configure UART1 for 9,600, 8-N-1 operation (the module's default).
    ROM_UARTConfigSetExpClk(UART1_BASE, ROM_SysCtlClockGet(), 9600,
                            (UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                             UART_CONFIG_PAR_NONE));

    // Interrupt when data arrives, and also when a few bytes have arrived and
    // then the line goes quiet (so short messages are not left waiting).
    ROM_UARTIntEnable(UART1_BASE, UART_INT_RX | UART_INT_RT);
    ROM_IntEnable(INT_UART1);
}



// Send one byte.  Waits if the UART can't take another byte yet.
void BT_TX_Byte(uint8_t c)
{
    ROM_UARTCharPut(UART1_BASE, c);
}

// Send a string.
void BT_TX_String(const char *s)
{
    while(*s)
    {
        BT_TX_Byte(*s++);
    }
}

// Number of received bytes waiting to be read.
uint32_t BT_RX_Available(void)
{
    return (rx_head - rx_tail) & (BT_RX_BUFFER_SIZE - 1);
}

// Take one received byte.  Only call when BT_RX_Available() > 0.
uint8_t BT_RX_Read(void)
{
    uint8_t c = rx_buffer[rx_tail];
    rx_tail = (rx_tail + 1) & (BT_RX_BUFFER_SIZE - 1);

    // There is room again, so let the interrupt resume if it stopped on a
    // full buffer.
    ROM_UARTIntEnable(UART1_BASE, UART_INT_RX | UART_INT_RT);

    return c;
}

//Takes data and posts it to phone. Data deconstructed from struct in main
void BT_Post_Log(uint32_t timestamp, uint32_t value, const char *msg)
{
	char msg_store[64]; //does this have to increase with the addition of value?
	
	if(msg == NULL)
	{
		return;
	}
	
	snprintf(msg_store, sizeof(msg_store), "[%lu] [%lu] %s\r\n", (unsigned long)timestamp, (unsigned long) value, msg);
	BT_TX_String(msg_store);
	
}

// UART1 interrupt: move every byte the UART has received into rx_buffer.
void BT_IntHandler(void)
{
    uint32_t status = ROM_UARTIntStatus(UART1_BASE, true);
    ROM_UARTIntClear(UART1_BASE, status);

    while(ROM_UARTCharsAvail(UART1_BASE))
    {
        uint32_t next = (rx_head + 1) & (BT_RX_BUFFER_SIZE - 1);

        // rx_buffer is full: stop reading.  The UART holds on to new bytes,
        // flow control pauses the module, and BT_RX_Read() turns this back on.
        if(next == rx_tail)
        {
            ROM_UARTIntDisable(UART1_BASE, UART_INT_RX | UART_INT_RT);
            return;
        }

        rx_buffer[rx_head] = ROM_UARTCharGetNonBlocking(UART1_BASE);
        rx_head = next;
    }
}

void UART1_Handler(void) {
	BT_IntHandler();
}

// Wait about the given number of milliseconds.
// Each SysCtlDelay loop is 3 clocks.
void delay_ms(uint32_t ms)
{
    while(ms--)
    {
        ROM_SysCtlDelay(ROM_SysCtlClockGet() / 3000);
    }
}

// Throw away anything received so far.
void BT_Flush(void)
{
    while(BT_RX_Available())
    {
        BT_RX_Read();
    }
}

// Set up the Bluetooth module with AT commands, sent "open loop": we don't
// read the replies, we just wait long enough for each command to finish.
// Call once at startup (interrupts must be on), before a phone connects.
void BT_Config(const char *name)
{
    // "+++" switches the module from data mode to command mode.
    BT_TX_String("+++\r\n");
    delay_ms(200);

    // Make the module's red MODE LED blink when data goes to or from the phone.
    BT_TX_String("AT+HWMODELED=BLEUART\r\n");
    delay_ms(200);

    // Set the Bluetooth name (the module saves it).
    BT_TX_String("AT+GAPDEVNAME=");
    BT_TX_String(name);
    BT_TX_String("\r\n");
    delay_ms(200);

    // Reset the module so the new name takes effect.  It restarts in the mode
    // its switch sets (data mode), so this also ends command mode.
    BT_TX_String("ATZ\r\n");
    delay_ms(1500);

    // Clear RX buffer to discard module's replies ("OK" ...) to config commands
    BT_Flush();
}


#define MAX_LINE_LEN 64
char line[MAX_LINE_LEN];
unsigned long line_len = 0;
//Gets message from phone and compares commands. 
//Returns 2 if logs need to be extracted. Returns 3 if logs need to be erased. Returns 4 if adding test logs.
int BT_Talk(char c)
{
	if(c =='\r' || c == '\n')
	{
		line[line_len] = '\0'; //Setting null terminator
		if(line_len > 0)
		{
			if(strcmp(line, "Logs") == 0) 
			{
				BT_TX_String("Loading Logs...\r\n");
				delay_ms(15);
				line_len = 0;
				return 2;
			}
			else if(strcmp(line, "Erase") == 0)
			{
				BT_TX_String("Erasing Logs...\r\n");
				delay_ms(15);
				line_len = 0;
				return 3;
			}
			else if(strcmp(line, "Test") == 0) //This is for adding test logs
			{
				BT_TX_String("Add Test Logs...\r\n");
				delay_ms(15);
				line_len = 0;
				return 4;
			}
			else
			{
				BT_TX_String("Not Recognized\r\n");
				line_len = 0;
				return 0;
			}
		}
	}
	else if(line_len < MAX_LINE_LEN - 1)
	{
		line[line_len++] = c;
	}
	return 1;
}

//Pulls all logs from memory and posts them via Bluetooth
void read_logs(void)
{
	const LogData *Logs = (const LogData *)FLASH_Address; //Pointer to the array of logs in memory
	
	for(uint32_t i=0; i<Max_Logs; i++) //Max_Logs prevents breaking out into non-approved memory locations
	{
				const LogData *current = &Logs[i];
				
				//Check if empty location
				if(is_empty(current))
				{
					break;
				}
				//ensure terminal value is attached to data
				char test_msg[Msg_Len+1];
				uint32_t j;
				for(j = 0; j< Msg_Len; j++)
				{
					test_msg[j] = current->message[j];
					if(test_msg[j] == '\0')
					{
						break;
					}
				}
				test_msg[j] = '\0'; //set to terminal value. Either it wasn't there or it's overwritten
				BT_Post_Log(current->timestamp, current->value, test_msg); 
				delay_ms(15);
	}
	
	
}

//function wrapper for the BT_RX_Available so it can work with other sensors in scheduler
//This was previously used in a local main for testing BT
void BT_Incoming_Messages(void)
{
		static uint8_t packet[6];          // packet being received
    static uint32_t count = 0;              // bytes received so far
		int BT_Return = 1;								//Value for what kind of command is received from BT
		while(BT_RX_Available())
		{
			uint8_t c = BT_RX_Read();
			// Wait for the '!' that starts a packet.
			if(count == 0 && c != '!')
            {
              BT_Return = BT_Talk(c);
							
							
							
							//Test for reading flash memory
							
							if(BT_Return == 2) //read all logs
							{
								read_logs();
								delay_ms(50);
							}
							if(BT_Return == 3) //erase logs
							{
								EraseLogs();
								delay_ms(50);
							}
							
							if(BT_Return == 4) //Write Test Log
							{
								WriteLogs(40000, 40, "Test Log");
								WriteLogs(50322, 60, "Test Log");
								WriteLogs(52645, 100, "Test Log");
								delay_ms(50);
							}
			continue;
						}
		
				if(count < sizeof(packet))
				{
						packet[count++] = c;
				}			
				//reset count after all 6 bytes in packet are received
				if(count >= sizeof(packet))
				{
					count = 0;
				}
		}
}


//*****************************************************************************
// Program
//*****************************************************************************



// Set up the clock, the UART0 debug console, and the Bluetooth UART.
void init(void)
{
    // Run directly from the 16 MHz crystal.
    ROM_SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC | SYSCTL_OSC_MAIN |
                       SYSCTL_XTAL_16MHZ);

    // Debug console: UART0 on GPIO A0/A1, 115,200 8-N-1, used by UARTprintf().
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);
    ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    ROM_GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTStdioConfig(0, 115200, ROM_SysCtlClockGet());

    // Bluetooth module on UART1.
    BT_Init();



    // Enable processor interrupts.
    ROM_IntMasterEnable();
}


//int main(void)
//{
//    init();  //Needed in actual Main
//    BT_Config(BT_NAME); //Needed in actual Main
//		update_log_address(); //update address on reset Needed in actual Main
//    UARTprintf("Connect to \"%s\" in the Bluefruit Connect app.\n", BT_NAME);
//		
//	
//	
//	
//	/*WriteLogs(100, "Temp Breach");
//		WriteLogs(250, "Temp Breach");
//		WriteLogs(3000, "Impact");
//		WriteLogs(25322, "Impact");*/
//		
//    while(1)
//    {
//        BT_Incoming_Messages(); //Check buffer -> Needed in actual Main
//			
//			
//			
//			
//			
//        /*while(BT_RX_Available())
//        {
//            uint8_t c = BT_RX_Read();

//            // Wait for the '!' that starts a packet.
//            if(count == 0 && c != '!')
//            {
//              BT_Return = BT_Talk(c);
//							
//							
//							
//							//Test for reading flash memory
//							
//							if(BT_Return == 2) //read all logs
//							{
//								read_logs();
//								delay_ms(50);
//								count = 0;
//							}
//							if(BT_Return == 3) //erase logs
//							{
//								EraseLogs();
//								delay_ms(50);
//								count = 0;
//							}
//							
//							if(BT_Return == 4) //Write Test Log
//							{
//								WriteLogs(40000, "Test Log");
//								WriteLogs(50322, "Test Log");
//								WriteLogs(52645, "Test Log");
//								delay_ms(50);
//								count = 0;
//							}
//						
//							
//							
//							continue;
//						}
//						
//            packet[count++] = c;

//				}*/
//    }
//}