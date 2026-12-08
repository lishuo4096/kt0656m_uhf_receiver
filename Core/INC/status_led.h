#ifndef STATUS_LED_H
#define STATUS_LED_H
#include <stdint.h>
extern uint8_t led_brightness;
extern uint32_t led_errors;
void Led_Init(void);
void Led_Task(uint32_t now);
void Led_Test(uint32_t now);
void Led_Irq(void);
#endif
