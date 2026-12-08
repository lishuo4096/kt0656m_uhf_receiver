#ifndef HOST_MAIN_H
#define HOST_MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef struct { int bus; } I2C_HandleTypeDef;
typedef int HAL_StatusTypeDef;
#define HAL_OK 0
#define HAL_ERROR 1
#define GPIOA ((void *)1)
#define GPIOB ((void *)2)
#define GPIO_PIN_SET 1
#define GPIO_PIN_RESET 0
#define GPIO_PIN_3 (1U<<3)
#define GPIO_PIN_4 (1U<<4)
#define GPIO_PIN_5 (1U<<5)
#define GPIO_PIN_9 (1U<<9)
#define GPIO_PIN_11 (1U<<11)
#define GPIO_PIN_12 (1U<<12)
#define FLASH_PAGE_SIZE 256U
#define FLASH_TYPEERASE_PAGEERASE 1
#define FLASH_TYPEPROGRAM_PAGE 1
#define I2C_MEMADD_SIZE_8BIT 1
#define I2C_MEMADD_SIZE_16BIT 2
#define EXTI4_15_IRQn 7
#define USART3_4_IRQn 29
typedef struct { uint32_t TypeErase, PageAddress, NbPages, SectorAddress, NbSectors; } FLASH_EraseInitTypeDef;
typedef struct { uint32_t SR,DR,CR1,CR3; } HostUart;
extern HostUart host_uart;
#define USART4 (&host_uart)
#define USART_SR_RXNE (1U<<5)
#define USART_SR_TXE (1U<<7)
#define USART_SR_TC (1U<<6)
#define USART_SR_ORE (1U<<3)
#define USART_SR_FE (1U<<1)
#define USART_SR_NE (1U<<2)
#define USART_SR_PE (1U<<0)
#define USART_CR1_TXEIE (1U<<7)
#define USART_CR1_RXNEIE (1U<<5)
#define USART_CR1_PEIE (1U<<8)
#define USART_CR3_EIE 1U
#define SET_BIT(r,b) ((r)|=(b))
#define CLEAR_BIT(r,b) ((r)&=~(b))
#define __DMB() ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(p) ((void)(p))
#define __HAL_GPIO_EXTI_CLEAR_IT(p) ((void)(p))
#define __HAL_UNLOCK(p) ((void)(p))
extern int pFlash;
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
void HAL_GPIO_WritePin(void *port,uint16_t pin,int value);
int HAL_GPIO_ReadPin(void *port,uint16_t pin);
void HAL_NVIC_SetPriority(int irq,int p,int sub);
void HAL_NVIC_EnableIRQ(int irq);
void NVIC_SystemReset(void);
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASH_Erase(FLASH_EraseInitTypeDef *e,uint32_t *err);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type,uint32_t address,uint32_t *data);
#endif
