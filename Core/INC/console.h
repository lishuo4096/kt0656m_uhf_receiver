#ifndef CONSOLE_H
#define CONSOLE_H
#include <stdint.h>
extern uint32_t console_rx_overflow, console_tx_overflow, console_uart_errors;
void Console_Init(void);
void Console_Task(uint32_t now);
void Console_Irq(void);
void Console_DmaIrq(void);
void Console_Print(const char *format, ...);
void Console_Status(void);
void Console_Parse(char *line);
extern uint32_t reset_cause;
#endif
