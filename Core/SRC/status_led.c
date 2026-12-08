#include "main.h"
#include "tim.h"
#include "status_led.h"
#include "rx_app.h"
#include <string.h>
/* SK6812MINI-HS: GRB, 800kbit/s. At 72MHz, 22/46 ticks are 306/639ns.
 * DMA includes 100us low before and after each 48-bit frame. */
#define RESET_SLOTS 80U
#define FRAME_SLOTS (RESET_SLOTS*2U+48U)
static uint16_t pwm[FRAME_SLOTS];
static DMA_HandleTypeDef led_dma;
static volatile uint8_t transmitting;
static uint32_t next_frame, test_until;
static uint32_t frame_started;
uint8_t led_brightness=32;
uint32_t led_errors;
static uint32_t test_start;
static uint8_t initialized;
void Led_Init(void)
{
    __HAL_RCC_DMA_CLK_ENABLE();
    led_dma.Instance=DMA1_Channel1;
    led_dma.Init.Direction=DMA_MEMORY_TO_PERIPH;
    led_dma.Init.PeriphInc=DMA_PINC_DISABLE;
    led_dma.Init.MemInc=DMA_MINC_ENABLE;
    led_dma.Init.PeriphDataAlignment=DMA_PDATAALIGN_HALFWORD;
    led_dma.Init.MemDataAlignment=DMA_MDATAALIGN_HALFWORD;
    led_dma.Init.Mode=DMA_NORMAL; led_dma.Init.Priority=DMA_PRIORITY_HIGH;
    if(HAL_DMA_Init(&led_dma)!=HAL_OK) { ++led_errors; return; }
    HAL_DMA_ChannelMap(&led_dma,DMA_CHANNEL_MAP_TIM3_CH1);
    __HAL_LINKDMA(&htim3,hdma[TIM_DMA_ID_CC1],led_dma);
    __HAL_TIM_DISABLE(&htim3);
    __HAL_TIM_SET_PRESCALER(&htim3,0);
    __HAL_TIM_SET_AUTORELOAD(&htim3,89);
    __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,0);
    htim3.Instance->EGR=TIM_EGR_UG;
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn,1,0); HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    initialized=1;
    /* An all-zero DMA frame latches both LEDs off before receiver startup. */
    memset(pwm,0,sizeof(pwm)); transmitting=1; frame_started=HAL_GetTick();
    if(HAL_TIM_PWM_Start_DMA(&htim3,TIM_CHANNEL_1,(uint32_t *)pwm,FRAME_SLOTS)!=HAL_OK) { transmitting=0; ++led_errors; }
}
void Led_Irq(void) { HAL_DMA_IRQHandler(&led_dma); }
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *h)
{
    if(h->Instance!=TIM3) return;
    (void)HAL_TIM_PWM_Stop_DMA(h,TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(h,TIM_CHANNEL_1,0);
    transmitting=0;
}
void HAL_TIM_ErrorCallback(TIM_HandleTypeDef *h)
{
    if(h->Instance==TIM3) { (void)HAL_TIM_PWM_Stop_DMA(h,TIM_CHANNEL_1); transmitting=0; ++led_errors; }
}
void Led_Test(uint32_t now) { test_start=now; test_until=now+3600U; }
void Led_Task(uint32_t now)
{
    if(!initialized) return;
    if(transmitting && now-frame_started>5U) {
        (void)HAL_TIM_PWM_Stop_DMA(&htim3,TIM_CHANNEL_1);
        __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,0);
        transmitting=0; ++led_errors;
    }
    if(transmitting || (int32_t)(now-next_frame)<0) return;
    next_frame=now+20U;
    uint8_t colors[2][3]={{0}};
    uint32_t phase=now%2000U;
    unsigned breath=phase<1000U ? phase : 2000U-phase;
    unsigned level=8U+(breath*247U/1000U);
    for(unsigned ch=0;ch<2;ch++) {
        uint8_t *rgb=colors[ch]; RxChannel *s=&rx[ch];
        if(test_until && (int32_t)(now-test_until)<0) {
            unsigned step=(now-test_start)/600U;
            if(step/3U==ch) rgb[step%3U]=255;
        } else if(!s->enabled && s->state==RX_OFF) { }
        else if(!s->online && s->state==RX_PARK) { if((now/250U)%2U==0) rgb[0]=255; }
        else if(s->local_mute || s->remote_mute) { rgb[0]=160; rgb[2]=255; }
        else switch(s->state) {
        case RX_BOOT: rgb[0]=rgb[1]=rgb[2]=(uint8_t)level; break;
        case RX_SCAN: case RX_FINE: rgb[2]=(uint8_t)level; break;
        case RX_PAIR: case RX_VERIFY: if((now/125U)%2U==0) { rgb[0]=255; rgb[1]=160; } break;
        case RX_LOCK: rgb[1]=255; break;
        case RX_HOLD: case RX_RECOVER: if((now/500U)%2U==0) { rgb[0]=255; rgb[1]=64; } break;
        case RX_FIXED: rgb[2]=255; rgb[1]=s->pilot?128:0; break;
        default: break;
        }
    }
    memset(pwm,0,sizeof(pwm));
    unsigned n=RESET_SLOTS;
    for(unsigned ch=0;ch<2;ch++) {
        static const uint8_t order[]={1,0,2};
        for(unsigned byte=0;byte<3;byte++) {
            uint8_t v=(uint8_t)((unsigned)colors[ch][order[byte]]*led_brightness/255U);
            for(unsigned bit=0;bit<8;bit++) pwm[n++]=(v & (0x80U>>bit)) ? 46U:22U;
        }
    }
    __HAL_TIM_SET_COUNTER(&htim3,0);
    transmitting=1; frame_started=now;
    if(HAL_TIM_PWM_Start_DMA(&htim3,TIM_CHANNEL_1,(uint32_t *)pwm,FRAME_SLOTS)!=HAL_OK) { transmitting=0; ++led_errors; }
}
