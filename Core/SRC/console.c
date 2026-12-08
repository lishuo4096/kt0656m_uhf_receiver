#include "console.h"
#include "rx_app.h"
#include "kt_async.h"
#include "status_led.h"
#include "usart.h"
#if RX_RSSI_STREAM
#include "rssi_proto.h"
#endif
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#if RX_RSSI_STREAM
#define CMD_RING 64U
#define CMD_MASK (CMD_RING-1U)
static uint8_t cmd_ring[CMD_RING];
static volatile uint16_t cmd_head, cmd_tail;
static uint8_t cmd_buf[RSSI_CMD_SIZE];
static uint8_t cmd_pos;
static uint8_t tx_frame[RSSI_FRAME_SIZE];
static DMA_HandleTypeDef uart4_tx_dma;
static volatile uint8_t dma_busy;
static uint32_t dma_started, sample_due;
static uint16_t sample_period_ms = 25U; /* Default 40 Hz ordinary RSSI stream */
static uint8_t frame_seq;
static uint8_t hp_raw, hp_stable;
static uint32_t hp_since;
uint32_t reset_cause;
uint32_t console_rx_overflow, console_tx_overflow, console_uart_errors;

static void uart4_dma_done(DMA_HandleTypeDef *d)
{
    (void)d;
    CLEAR_BIT(USART4->CR3, USART_CR3_DMAT);
    dma_busy = 0;
}
void Console_Print(const char *format, ...) { (void)format; }
void Console_Status(void) {}
void Console_Parse(char *text) { (void)text; }
void Console_DmaIrq(void) { HAL_DMA_IRQHandler(&uart4_tx_dma); }
void Console_Init(void)
{
    cmd_head = cmd_tail = 0; cmd_pos = 0; dma_busy = 0; frame_seq = 0;
    hp_raw = hp_stable = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_SET;
    hp_since = HAL_GetTick();
    __HAL_RCC_DMA_CLK_ENABLE();
    uart4_tx_dma.Instance = DMA1_Channel2;
    uart4_tx_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
    uart4_tx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
    uart4_tx_dma.Init.MemInc = DMA_MINC_ENABLE;
    uart4_tx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    uart4_tx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    uart4_tx_dma.Init.Mode = DMA_NORMAL;
    uart4_tx_dma.Init.Priority = DMA_PRIORITY_MEDIUM;
    if (HAL_DMA_Init(&uart4_tx_dma) == HAL_OK) {
        HAL_DMA_ChannelMap(&uart4_tx_dma, DMA_CHANNEL_MAP_USART4_WR);
        uart4_tx_dma.XferCpltCallback = uart4_dma_done;
        uart4_tx_dma.XferErrorCallback = uart4_dma_done;
        HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 1, 0);
        HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
    }
    HAL_NVIC_SetPriority(USART3_4_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART3_4_IRQn);
    SET_BIT(USART4->CR1, USART_CR1_RXNEIE | USART_CR1_PEIE);
    SET_BIT(USART4->CR3, USART_CR3_EIE);
    sample_due = HAL_GetTick() + sample_period_ms;
}
void Console_Irq(void)
{
    uint32_t sr = USART4->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        uint8_t c = (uint8_t)USART4->DR;
        if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
            ++console_uart_errors;
        } else {
            unsigned next = (cmd_head + 1U) & CMD_MASK;
            if (next == cmd_tail) ++console_rx_overflow;
            else { cmd_ring[cmd_head] = c; __DMB(); cmd_head = (uint16_t)next; }
        }
    }
}
static void handle_cmd(uint8_t cmd, uint8_t arg)
{
    if (cmd == RSSI_CMD_SET_PERIOD_5MS) {
        if (arg < 3U) arg = 3U;
        if (arg > 50U) arg = 50U;
        sample_period_ms = (uint16_t)arg * 5U;
    } else if (cmd == RSSI_CMD_RESCAN) {
        if (arg == 0U) { (void)Rx_Scan(0); (void)Rx_Scan(1); }
        else if (arg == 1U || arg == 2U) (void)Rx_Scan(arg - 1U);
    } else if (cmd == RSSI_CMD_FORGET_ALL) {
        Rx_Forget(0); Rx_Forget(1); (void)Rx_Save();
    }
}
void Console_Task(uint32_t now)
{
    /* Process optional 5-byte host control commands. */
    while (cmd_tail != cmd_head) {
        uint8_t b = cmd_ring[cmd_tail];
        cmd_tail = (uint16_t)((cmd_tail + 1U) & CMD_MASK);
        if (cmd_pos == 0U) {
            if (b == RSSI_CMD_SYNC0) cmd_buf[cmd_pos++] = b;
        } else if (cmd_pos == 1U) {
            if (b == RSSI_CMD_SYNC1) cmd_buf[cmd_pos++] = b;
            else cmd_pos = (b == RSSI_CMD_SYNC0) ? 1U : 0U;
        } else {
            cmd_buf[cmd_pos++] = b;
            if (cmd_pos >= RSSI_CMD_SIZE) {
                if (cmd_buf[4] == rssi_cmd_chk(cmd_buf[2], cmd_buf[3])) {
                    handle_cmd(cmd_buf[2], cmd_buf[3]);
                }
                cmd_pos = 0U;
            }
        }
    }
    /* Guard against stuck DMA transfer (>5ms timeout; 16B @ 460800 takes 0.35ms). */
    if (dma_busy && (uint32_t)(now - dma_started) > 5U) {
        CLEAR_BIT(USART4->CR3, USART_CR3_DMAT);
        (void)HAL_DMA_Abort(&uart4_tx_dma);
        dma_busy = 0;
        ++console_tx_overflow;
    }
    uint8_t locked1 = (rx[0].online && rx[0].enabled && rx[0].state == RX_LOCK);
    uint8_t locked2 = (rx[1].online && rx[1].enabled && rx[1].state == RX_LOCK);
    if (dma_busy || (int32_t)(now - sample_due) < 0) return;
    sample_due = now + sample_period_ms;

    /* Always read fresh ordinary RSSI (0x020C, NOT FAST_RSSI 0x020A) and SNR (0x020D)
     * whenever the chip is online and not mid-PLL-tune, regardless of lock state. */
    for (unsigned ch = 0; ch < 2U; ++ch) {
        if (rx[ch].online && rx[ch].enabled && !rx[ch].busy) {
            (void)KT_ReadChecked(rx_dev[ch], KT0656M_REG_TOP_STATUS3, &rx[ch].rssi);
            (void)KT_ReadChecked(rx_dev[ch], KT0656M_REG_TOP_STATUS4, &rx[ch].snr);
        }
    }
    uint8_t flags = 0U;
    if (locked1) flags |= RSSI_FLAG_CH1_LOCK;
    if (locked2) flags |= RSSI_FLAG_CH2_LOCK;
    if (rx[0].pilot) flags |= RSSI_FLAG_CH1_PILOT;
    if (rx[1].pilot) flags |= RSSI_FLAG_CH2_PILOT;
    if (rx[0].aux_ok) flags |= RSSI_FLAG_CH1_AUX;
    if (rx[1].aux_ok) flags |= RSSI_FLAG_CH2_AUX;
    if (rx[0].local_mute || rx[0].remote_mute) flags |= RSSI_FLAG_CH1_MUTE;
    if (rx[1].local_mute || rx[1].remote_mute) flags |= RSSI_FLAG_CH2_MUTE;

    tx_frame[0] = RSSI_SYNC0;
    tx_frame[1] = RSSI_SYNC1;
    tx_frame[2] = RSSI_PROTO_VER;
    tx_frame[3] = flags;
    tx_frame[4] = (uint8_t)(now);
    tx_frame[5] = (uint8_t)(now >> 8);
    tx_frame[6] = (uint8_t)(now >> 16);
    tx_frame[7] = (uint8_t)(now >> 24);
    tx_frame[8] = rx[0].online ? rx[0].rssi : 0U;
    tx_frame[9] = rx[0].online ? rx[0].snr : 0U;
    tx_frame[10] = (uint8_t)(((uint8_t)rx[0].state << 4) | (rx[0].idx & 0x0FU));
    tx_frame[11] = rx[1].online ? rx[1].rssi : 0U;
    tx_frame[12] = rx[1].online ? rx[1].snr : 0U;
    tx_frame[13] = (uint8_t)(((uint8_t)rx[1].state << 4) | (rx[1].idx & 0x0FU));
    tx_frame[14] = frame_seq++;
    tx_frame[15] = rssi_crc8(&tx_frame[2], 13U);

    dma_busy = 1;
    dma_started = now;
    if (HAL_DMA_Start_IT(&uart4_tx_dma, (uint32_t)tx_frame,
                         (uint32_t)&USART4->DR, RSSI_FRAME_SIZE) == HAL_OK) {
        SET_BIT(USART4->CR3, USART_CR3_DMAT);
    } else {
        dma_busy = 0;
        ++console_tx_overflow;
    }
}
#else
void Console_DmaIrq(void) {}
#define RING 1024U
#define MASK (RING-1U)
static uint8_t rx_ring[RING],tx_ring[RING];
static volatile uint16_t rx_head,rx_tail,tx_head,tx_tail;
static volatile uint8_t lost;
static char line[128];
static unsigned line_length;
static uint8_t discard, previous_cr, hp_raw, hp_stable;
static uint32_t hp_since, watch_ms, watch_due, reboot_due;
static uint8_t reboot_pending;
uint32_t reset_cause;
uint32_t console_rx_overflow,console_tx_overflow,console_uart_errors;
void Console_Print(const char *format,...)
{
    char b[384]; va_list args; va_start(args,format);
    int n=vsnprintf(b,sizeof(b),format,args); va_end(args);
    if(n<=0) return;
    if((unsigned)n>=sizeof(b)) { ++console_tx_overflow; return; }
    unsigned available=(tx_tail-tx_head-1U)&MASK;
    if((unsigned)n>available) { ++console_tx_overflow; return; }
    unsigned h=tx_head;
    for(int i=0;i<n;i++) { tx_ring[h]=b[i]; h=(h+1U)&MASK; }
    __DMB(); tx_head=(uint16_t)h;
    SET_BIT(USART4->CR1,USART_CR1_TXEIE);
}
void Console_Init(void)
{
    rx_head=rx_tail=tx_head=tx_tail=0;
    hp_raw=hp_stable=HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_3)==GPIO_PIN_SET;
    hp_since=HAL_GetTick();
    HAL_NVIC_SetPriority(USART3_4_IRQn,0,0); HAL_NVIC_EnableIRQ(USART3_4_IRQn);
    SET_BIT(USART4->CR1,USART_CR1_RXNEIE|USART_CR1_PEIE);
    SET_BIT(USART4->CR3,USART_CR3_EIE);
    Console_Print("\r\nOK UHF_MIC_RX 1.0 reset=0x%08lX UART4=115200/8N1\r\n",(unsigned long)reset_cause);
}
void Console_Irq(void)
{
    uint32_t sr=USART4->SR;
    if(sr & (USART_SR_RXNE|USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)) {
        uint8_t c=(uint8_t)USART4->DR; /* SR then DR clears error flags and RXNE */
        if(sr & (USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE)) { ++console_uart_errors; lost=1; }
        else {
            unsigned next=(rx_head+1U)&MASK;
            if(next==rx_tail) { ++console_rx_overflow; lost=1; }
            else { rx_ring[rx_head]=c; __DMB(); rx_head=(uint16_t)next; }
        }
    }
    if((sr & USART_SR_TXE) && (USART4->CR1 & USART_CR1_TXEIE)) {
        if(tx_tail==tx_head) CLEAR_BIT(USART4->CR1,USART_CR1_TXEIE);
        else { USART4->DR=tx_ring[tx_tail]; tx_tail=(tx_tail+1U)&MASK; }
    }
}
void Console_Status(void)
{
    Console_Print("OK audio=%s format=%s amp=%u amp_pin=%u hp_raw=%u hp_stable=%u rx_overflow=%lu tx_overflow=%lu uart_errors=%lu led_errors=%lu\r\n",
        Rx_AudioAvailable()?"ready":"no-master-clock",kt_audio_48k?"48000/16":"96000/24",rx_amp_mode,
        HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_4)==GPIO_PIN_SET,hp_raw,hp_stable,
        (unsigned long)console_rx_overflow,(unsigned long)console_tx_overflow,(unsigned long)console_uart_errors,(unsigned long)led_errors);
    for(unsigned i=0;i<2;i++) {
        RxChannel *s=&rx[i];
        Console_Print("OK ch=%u state=%s online=%u enabled=%u uid=%04X freq=%lu idx=%u pilot=%u aux=%u rssi=%u snr=%u peak=%u batt_mv=%u volume=%u mute=%u remote_mute=%u busy=%u io_errors=%lu tune_errors=%lu\r\n",
            i+1U,Rx_StateName(s->state),s->online,s->enabled,s->uid,(unsigned long)s->frequency,s->idx,s->pilot,s->aux_ok,s->rssi,s->snr,s->peak,s->battery_mv,s->volume,s->local_mute,s->remote_mute,s->busy,
            (unsigned long)rx_dev[i]->io_errors,(unsigned long)s->tune_errors);
    }
}
static int number(const char *s,uint32_t max,uint32_t *v)
{
    if(!s || !*s || *s=='-' || *s=='+') return 0;
    char *end; errno=0;
    unsigned long n=strtoul(s,&end,(s[0]=='0' && (s[1]=='x'||s[1]=='X'))?16:10);
    if(errno || *end || end==s || n>max) return 0;
    *v=(uint32_t)n; return 1;
}
static int boolean(const char *s,uint8_t *v)
{
    if(!strcmp(s,"on")) { *v=1; return 1; }
    if(!strcmp(s,"off")) { *v=0; return 1; }
    return 0;
}
void Console_Parse(char *text)
{
    char *argv[6]; unsigned argc=0;
    char *p=strtok(text," \t");
    while(p && argc<6U) { argv[argc++]=p; p=strtok(NULL," \t"); }
    if(!argc) return;
    if(p || argc==6U) { Console_Print("ERR arguments\r\n"); return; }
    uint32_t ch=0,value=0,bits=0; uint8_t flag=0;
    const char *cmd=argv[0]; int result=0;
    if(argc==1 && !strcmp(cmd,"help")) {
        Console_Print("OK help: status|version|watch <100..60000|off>|scan <1|2|all>\r\n");
        Console_Print("OK freq <ch> <630000..690000>|volume <ch> <0..31>|mute <ch> <on|off>\r\n");
        Console_Print("OK channel <ch> <on|off>|bindings|forget <ch|all>|amp <on|off|auto>\r\n");
        Console_Print("OK led brightness <0..255>|led test|audio <96000 24|48000 16>\r\n");
        Console_Print("OK diag <ch>|reg read <ch> <0x0000..0x02FF>|hp|save|defaults|reboot\r\n"); return;
    } else if(argc==1 && !strcmp(cmd,"version")) {
        Console_Print("OK UHF_MIC_RX 1.0 build=%s %s reset=0x%08lX\r\n",__DATE__,__TIME__,(unsigned long)reset_cause); return;
    } else if(argc==1 && !strcmp(cmd,"status")) { Console_Status(); return;
    } else if(argc==2 && !strcmp(cmd,"watch")) {
        if(!strcmp(argv[1],"off")) watch_ms=0;
        else if(number(argv[1],60000,&value) && value>=100U) watch_ms=value;
        else goto syntax;
        watch_due=HAL_GetTick()+watch_ms;
    } else if(argc==2 && (!strcmp(cmd,"scan") || !strcmp(cmd,"forget"))) {
        unsigned first,last;
        if(!strcmp(argv[1],"all")) { first=0; last=1; }
        else if(number(argv[1],2,&ch) && ch>=1) first=last=ch-1U;
        else goto syntax;
        for(unsigned i=first;i<=last;i++) {
            if(!strcmp(cmd,"forget")) Rx_Forget(i);
            else if(Rx_Scan(i)!=0) result=-1;
        }
        if(!strcmp(cmd,"forget")) result=Rx_Save();
    } else if(argc==3 && (!strcmp(cmd,"freq")||!strcmp(cmd,"volume")||!strcmp(cmd,"mute")||!strcmp(cmd,"channel"))) {
        if(!number(argv[1],2,&ch) || ch<1U) goto syntax;
        --ch;
        if(!strcmp(cmd,"freq")) { if(!number(argv[2],690000,&value)||value<630000) goto syntax; result=Rx_Frequency(ch,value); }
        else if(!strcmp(cmd,"volume")) { if(!number(argv[2],31,&value)) goto syntax; Rx_SetVolume(ch,(uint8_t)value); }
        else { if(!boolean(argv[2],&flag)) goto syntax;
            if(!strcmp(cmd,"mute")) Rx_SetMute(ch,flag); else Rx_Enable(ch,flag);
        }
    } else if(argc==1 && !strcmp(cmd,"bindings")) {
        for(unsigned i=0;i<2;i++) Console_Print("OK ch=%u uid=%04X vid=%04X idx=%u\r\n",i+1U,rx[i].uid,rx[i].vid,rx[i].idx);
        return;
    } else if(argc==2 && !strcmp(cmd,"amp")) {
        if(!strcmp(argv[1],"auto")) rx_amp_mode=2;
        else if(boolean(argv[1],&flag)) rx_amp_mode=flag; else goto syntax;
    } else if(argc==2 && !strcmp(cmd,"led") && !strcmp(argv[1],"test")) Led_Test(HAL_GetTick());
    else if(argc==3 && !strcmp(cmd,"led") && !strcmp(argv[1],"brightness")) {
        if(!number(argv[2],255,&value)) goto syntax;
        led_brightness=(uint8_t)value;
    } else if(argc==3 && !strcmp(cmd,"audio")) {
        if(!number(argv[1],96000,&value)||!number(argv[2],24,&bits)) goto syntax;
        result=Rx_Audio(value,bits);
    } else if(argc==2 && !strcmp(cmd,"diag")) {
        if(!number(argv[1],2,&ch)||ch<1) goto syntax;
        KT0656M_Dev *d=rx_dev[ch-1U];
        if(!d->online) { result=-1; }
        else {
            const uint16_t regs[]={0x192,0x193,0x10F,0x61,0x219,0x50,0x51,0x52};
            uint8_t values[8];
            for(unsigned i=0;i<8;i++) if(KT_ReadChecked(d,regs[i],&values[i])!=0) { result=-1; break; }
            if(!result) Console_Print("OK ch=%lu id=%02X%02X rev=%02X pll=%02X afc=%d sai=%02X/%02X/%02X irq=%lu io_errors=%lu\r\n",
                (unsigned long)ch,values[0],values[1],values[2],values[3],(int)(int8_t)values[4],values[5],values[6],values[7],(unsigned long)d->irq_cnt,(unsigned long)d->io_errors);
        }
    } else if(argc==4 && !strcmp(cmd,"reg") && !strcmp(argv[1],"read")) {
        if(!number(argv[2],2,&ch)||ch<1||!number(argv[3],0x2FF,&value)) goto syntax;
        /* Exclude read-to-latch/read-to-clear diagnostics during active tuning. */
        if(rx[ch-1].busy) result=-1;
        else { uint8_t v=0; result=KT_ReadChecked(rx_dev[ch-1],(uint16_t)value,&v);
            if(!result) Console_Print("OK reg ch=%lu address=0x%04lX value=0x%02X\r\n",(unsigned long)ch,(unsigned long)value,v);
        }
    } else if(argc==1 && !strcmp(cmd,"hp")) {
        Console_Print("OK hp raw=%u stable=%u polarity=unconfirmed debounce_ms=30\r\n",hp_raw,hp_stable); return;
    } else if(argc==1 && !strcmp(cmd,"save")) result=Rx_Save();
    else if(argc==1 && !strcmp(cmd,"defaults")) Rx_Defaults();
    else if(argc==1 && !strcmp(cmd,"reboot")) { reboot_pending=1; reboot_due=HAL_GetTick()+250U; }
    else goto syntax;
    Console_Print(result==0?"OK %s\r\n":"ERR %s failed\r\n",cmd); return;
syntax:
    Console_Print("ERR syntax; type help\r\n");
}
void Console_Task(uint32_t now)
{
    if(lost) {
        uint32_t primask=__get_PRIMASK(); __disable_irq();
        lost=0; rx_tail=rx_head; __set_PRIMASK(primask);
        discard=1; line_length=0; Console_Print("ERR rx-data-lost; resend line\r\n");
    }
    for(unsigned budget=0;budget<64 && rx_tail!=rx_head;budget++) {
        uint8_t c=rx_ring[rx_tail]; rx_tail=(rx_tail+1U)&MASK;
        if(c=='\r'||c=='\n') {
            if(c=='\n' && previous_cr) { previous_cr=0; continue; }
            previous_cr=c=='\r';
            if(discard) { discard=0; line_length=0; Console_Print("ERR line-discarded\r\n"); }
            else { line[line_length]=0; Console_Print("\r\n"); Console_Parse(line); line_length=0; }
        } else {
            previous_cr=0;
            if(discard) continue;
            if(c==8 || c==127) { if(line_length) { --line_length; Console_Print("\b \b"); } }
            else if(c>=32U && c<127U) {
                if(line_length>=sizeof(line)-1U) { discard=1; line_length=0; }
                else { line[line_length++]=(char)c; Console_Print("%c",c); }
            } else if(c!='\t') { discard=1; line_length=0; }
            else if(line_length<sizeof(line)-1U) line[line_length++]=' ';
            else { discard=1; line_length=0; }
        }
    }
    uint8_t hp=HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_3)==GPIO_PIN_SET;
    if(hp!=hp_raw) { hp_raw=hp; hp_since=now; }
    if(hp!=hp_stable && now-hp_since>=30U) { hp_stable=hp; Console_Print("EVT hp stable=%u\r\n",hp); }
    if(watch_ms && (int32_t)(now-watch_due)>=0) { watch_due=now+watch_ms; Console_Status(); }
    if(reboot_pending && (int32_t)(now-reboot_due)>=0 && tx_head==tx_tail && (USART4->SR & USART_SR_TC)) NVIC_SystemReset();
}
#endif
