#include "main.h"
#include "i2c.h"
#include "i2c_driver.h"
#include "kt_async.h"
#include "kt_link_proto.h"
#include "rx_app.h"
#include "rx_config.h"
#include "console.h"
#include "status_led.h"
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <assert.h>
I2C_HandleTypeDef hi2c1={1},hi2c2={0};
HostUart host_uart;
int pFlash;
uint8_t led_brightness=32;
uint32_t led_errors;
static uint32_t tick;
static uint8_t regs[2][768],fail_io[2],fail_pll[2];
static int fail_read_reg[2]={-1,-1};
static int fail_program;
static char output[65536];
static unsigned output_used;
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick+=ms; }
void HAL_GPIO_WritePin(void *p,uint16_t pin,int v) {(void)p;(void)pin;(void)v;}
int HAL_GPIO_ReadPin(void *p,uint16_t pin) {(void)p;(void)pin;return 1;}
void HAL_NVIC_SetPriority(int irq,int p,int s) {(void)irq;(void)p;(void)s;}
void HAL_NVIC_EnableIRQ(int irq) {(void)irq;}
void NVIC_SystemReset(void) { assert(!"unexpected reset"); }
void Led_Test(uint32_t now) {(void)now;}
HAL_StatusTypeDef HAL_FLASH_Unlock(void){return 0;}
HAL_StatusTypeDef HAL_FLASH_Lock(void){return 0;}
HAL_StatusTypeDef HAL_FLASH_Erase(FLASH_EraseInitTypeDef *e,uint32_t *err)
{ (void)err;memset((void *)(uintptr_t)e->PageAddress,0xFF,256);return 0; }
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t t,uint32_t addr,uint32_t *data)
{ (void)t;memcpy((void *)(uintptr_t)addr,data,fail_program?128:256);return fail_program?1:0; }
int8_t I2C_ReadReg(I2C_HandleTypeDef *h,uint8_t address,uint16_t reg,uint16_t width,uint8_t *b,uint16_t len)
{
    assert(address==0x31 && width==I2C_REG_ADDR_16 && len==1 && reg<768);
    unsigned ch=(unsigned)h->bus;
    if(fail_io[ch] || fail_read_reg[ch]==reg) return -1;
    if(reg==0x108) regs[ch][reg]&=~0x10U;
    if(reg==0x61 && fail_pll[ch]) *b=0; else *b=regs[ch][reg];
    return 0;
}
int8_t I2C_WriteReg(I2C_HandleTypeDef *h,uint8_t address,uint16_t reg,uint16_t width,const uint8_t *b,uint16_t len)
{
    assert(address==0x31 && width==I2C_REG_ADDR_16 && len==1 && reg<768);
    unsigned ch=(unsigned)h->bus;
    if(fail_io[ch]) return -1;
    regs[ch][reg]=*b;
    if(reg==0x47 && (*b&1U)) regs[ch][0x61]|=1U;
    return 0;
}
static void drain(void)
{
    while(host_uart.CR1 & USART_CR1_TXEIE) {
        host_uart.SR=USART_SR_TXE|USART_SR_TC;
        uint16_t before=0; (void)before;
        Console_Irq();
        if(host_uart.CR1 & USART_CR1_TXEIE) {
            assert(output_used<sizeof(output)-1); output[output_used++]=(char)host_uart.DR;
        }
    }
    output[output_used]=0;
}
static void air(unsigned ch,uint16_t uid,unsigned idx)
{
    uint16_t a[4]; a[0]=uid;a[1]=KT_LINK_VID;
    a[2]=kt_link_aux_c((uint8_t)idx,3000U);a[3]=kt_link_fold16((uint32_t)a[0]+a[1]+a[2]);
    regs[ch][0x209]=0xC1;
    for(unsigned i=0;i<4;i++) { regs[ch][0x248+i*2]=(uint8_t)(a[i]>>8);regs[ch][0x249+i*2]=(uint8_t)a[i]; }
}
static void run(unsigned ms)
{ while(ms--) { ++tick;Rx_Task(tick);drain(); } }
static void command(const char *s)
{ char b[128];strcpy(b,s);Console_Parse(b);drain(); }
static void input(const char *s)
{
    while(*s) { host_uart.SR=USART_SR_RXNE;host_uart.DR=(uint8_t)*s++;Console_Irq();Console_Task(tick);drain(); }
}
int main(void)
{
    for (unsigned idx=0;idx<16;idx++) {
        for (unsigned mv=2750;mv<=4200;mv++) {
            uint16_t c=kt_link_aux_c((uint8_t)idx,(uint16_t)mv);
            assert(kt_link_aux_c_idx(c)==idx);
            assert(kt_link_aux_c_batt(c)==mv);
            assert((c & 0xFFFU)==mv-2750U);
        }
        assert(kt_link_aux_c_batt(kt_link_aux_c((uint8_t)idx,0))==0);
        assert(kt_link_aux_c_batt(kt_link_aux_c((uint8_t)idx,2000))==2750);
        assert(kt_link_aux_c_batt(kt_link_aux_c((uint8_t)idx,5000))==4200);
    }
    puts("PASS V2 battery: all 1451 mV values x 16 channels, clamps, unknown");
    void *flash=VirtualAlloc((void *)0x08010000,65536,MEM_RESERVE|MEM_COMMIT,PAGE_READWRITE);
    assert(flash==(void *)0x08010000);memset(flash,0xFF,65536);
    /* Exhaustive protocol table bounds and minimum spacing for all valid 16-bit identities. */
    for(unsigned uid=1;uid<=65535;uid++) {
        uint32_t table[16];kt_link_build_table((uint16_t)uid,table);
        assert(table[0]>=630000 && table[15]<=690000);
        for(unsigned i=1;i<16;i++) assert(table[i]-table[i-1]>=KT_LINK_D_MIN_KHZ);
    }
    puts("PASS 65535 protocol identities: bounds and spacing");
    RxConfig a,b;assert(Config_Load(&a)<0);a.volume[0]=17;assert(Config_Save(&a)==0);
    a.volume[0]=18;fail_program=1;assert(Config_Save(&a)<0);fail_program=0;
    assert(Config_Load(&b)==0 && b.volume[0]==17);
    for(unsigned i=0;i<20;i++){a.volume[0]=(uint8_t)i;assert(Config_Save(&a)==0);assert(Config_Load(&b)==0 && b.volume[0]==i);}
    puts("PASS configuration: torn-write fallback and 20 alternating commits");
    memset(flash,0xFF,65536);
    for(unsigned ch=0;ch<2;ch++) { regs[ch][0x192]=0x4B;regs[ch][0x193]=0x54;regs[ch][0x7F]=1;regs[ch][0x10F]=0x11; }
    Console_Init();drain();Rx_Init();drain();
    air(0,0x1234,8);air(1,0x5678,4);run(1600);
    assert(rx[0].state==RX_LOCK && rx[1].state==RX_LOCK && rx[0].uid!=rx[1].uid);
    assert(rx[0].battery_mv==3000 && rx[1].battery_mv==3000);
    puts("PASS two independent receivers pair and lock");
    uint16_t uid=rx[0].uid;uint8_t idx=rx[0].idx;
    air(0,0x9999,2);run(180);assert(rx[0].uid==uid && rx[0].idx==idx);
    puts("PASS foreign UID cannot update tracked frequency index");
    fail_io[0]=1;run(500);assert(rx[0].state==RX_PARK && !rx[0].pilot && rx[1].state==RX_LOCK);
    puts("PASS I2C faults park only the affected receiver and never fake pilot");
    fail_io[0]=0;fail_pll[0]=1;run(3000);assert(rx[0].state!=RX_LOCK);
    puts("PASS PLL timeout cannot enter LOCK");
    fail_pll[0]=0;
    command("volume 2 23");assert(rx[1].volume==23);
    command("volume 2 -1");command("volume 2 42949672960");command("volume 2 24junk");assert(rx[1].volume==23);
    input("volume 2 12\r\n");assert(rx[1].volume==12);
    input("volume 2 15\b3\n");assert(rx[1].volume==13);
    input("volume 2 20 ");for(unsigned i=0;i<140;i++)input(" ");input("\n");assert(rx[1].volume==13);
    input("volume 2 14\n");assert(rx[1].volume==14);
    puts("PASS terminal: numeric bounds, CRLF, backspace, overlong line and recovery");
    /* RX ring overflow: no partial/truncated command may execute. */
    for(unsigned i=0;i<1200;i++) { host_uart.SR=USART_SR_RXNE;host_uart.DR='x';Console_Irq(); }
    Console_Task(tick);drain();input("volume 2 1\n");assert(rx[1].volume==14);
    input("volume 2 19\n");assert(rx[1].volume==19 && console_rx_overflow>0);
    puts("PASS terminal RX overflow discards damaged line and resumes");
    command("mute 2 on");assert(rx[1].local_mute && g_kt2.volume==0);
    command("mute 2 off");assert(!rx[1].local_mute);
    command("freq 2 660000");run(400);assert(rx[1].state==RX_FIXED && g_kt2.volume==0);
    puts("PASS mute gate and fixed-frequency diagnostic never claim LOCK");
    /* A-revision full calibration is staged, and preserves the shared SAI registers. */
    g_kt2.version=KT0656M_VER_A;
    regs[1][KT0656M_REG_VCO_RDY]=0x40;
    regs[1][KT0656M_REG_VCOCNT0]=0x80;
    regs[1][KT0656M_REG_VCOCNT1]=1;
    regs[1][KT0656M_REG_VCOCNT2]=0;
    regs[1][KT0656M_REG_VCOFREQ0]=0;
    regs[1][KT0656M_REG_VCOFREQ1]=0;
    regs[1][KT0656M_REG_VCOFREQ2]=64;
    regs[1][KT0656M_REG_PLL_RESET_EN]=8;
    uint8_t sai=regs[1][0x52];
    uint32_t start=tick;
    assert(KT_Start(&g_kt2,660003,1,tick)==0);
    assert((regs[1][0x47]>>4)==(660003U&15U));
    int result=0;
    for(unsigned i=0;i<300 && !result;i++) {
        ++tick;uint32_t before=tick;result=KT_Poll(&g_kt2,tick);assert(tick==before);
    }
    assert(result==1 && tick-start<300 && regs[1][0x52]==sai);
    assert(!(regs[1][KT0656M_REG_RESET_CTRL]&0x14));
    puts("PASS A-revision calibration, exact low frequency bits and continuous SAI configuration");
    regs[1][KT0656M_REG_VCOCNT0]=0;
    assert(KT_Start(&g_kt2,660003,1,tick)==0);result=0;
    for(unsigned i=0;i<300 && !result;i++) result=KT_Poll(&g_kt2,++tick);
    assert(result==-2 && !(regs[1][KT0656M_REG_RESET_CTRL]&0x14));
    assert(!(regs[1][KT0656M_REG_LO_BAND_CALI]&0x40));
    puts("PASS A-revision measurement timeout restores calibration/reset controls");
    /* Restart cleanly to exercise duplicate-claim arbitration and bad AUX rejection. */
    KT_Cancel(&g_kt1);KT_Cancel(&g_kt2);memset(flash,0xFF,65536);
    for(unsigned c=0;c<2;c++) { regs[c][0x10F]=0x11;fail_pll[c]=0;fail_io[c]=0; }
    Rx_Init();drain();air(0,0xABCD,3);air(1,0xABCD,3);run(1400);
    assert((rx[0].state==RX_LOCK)+(rx[1].state==RX_LOCK)==1);
    puts("PASS only one slot can claim a single microphone identity");
    unsigned locked=rx[0].state==RX_LOCK?0:1;
    rx[locked].local_mute=1;
    rx_dev[locked]->burst_new=1;
    rx_dev[locked]->burst_data=(uint16_t)(0xA000U|(KT_LINK_OP_MUTE_ON<<8));
    regs[locked][0x209]=0;run(1300);
    assert(rx[locked].state==RX_HOLD && rx[locked].remote_mute);
    air(locked,0xABCD,3);run(500);
    assert(rx[locked].state==RX_LOCK && rx[locked].local_mute && !rx[locked].remote_mute);
    puts("PASS mute announcement before carrier loss and identity-checked recovery preserve local mute");
    unsigned free_ch=rx[0].state==RX_LOCK?1:0;
    air(free_ch,0xBCDE,5);regs[free_ch][0x24F]^=1U;run(700);
    assert(rx[free_ch].state!=RX_LOCK);
    puts("PASS corrupt AUX checksum cannot establish a lock");
    rx[locked].volume=7; /* unsaved console setting must not hitchhike on an automatic bind */
    air(free_ch,0xBCDE,5);run(1800);
    assert(rx[free_ch].state==RX_LOCK);
    assert(Config_Load(&b)==0 && b.uid[free_ch]==0xBCDE && b.volume[locked]==31);
    puts("PASS auto-binding saves identity without persisting unrelated unsaved settings");
    regs[1][KT0656M_REG_INT_FLAG]=KT0656M_INT_FLAG_BURST_MSK;
    regs[1][KT0656M_REG_BURST_DATAH]=0xA1;
    regs[1][KT0656M_REG_BURST_DATAL]=5;
    g_kt2.burst_new=0;fail_read_reg[1]=KT0656M_REG_BURST_DATAL;
    KT0656M_ProcessInt(&g_kt2);
    assert(!g_kt2.burst_new && g_kt2.irq_pending);
    fail_read_reg[1]=-1;KT0656M_ProcessInt(&g_kt2);
    assert(g_kt2.burst_new && g_kt2.burst_data==0xA105);
    puts("PASS partial BURST read failure cannot publish a fabricated command");
    /* Weak false pilot without PKG_SYNC/RSSI/SNR must not stall wide scan in PAIR. */
    Rx_Forget(free_ch);
    regs[free_ch][0x209]=0x80; regs[free_ch][0x20C]=0x20; regs[free_ch][0x20D]=0x30;
    run(250);
    assert(rx[free_ch].state==RX_SCAN);
    puts("PASS weak false pilot ignored during wide scan");
    /* Duplicate binding already claimed by the other slot skips straight to allow_new. */
    rx[free_ch].uid=rx[locked].uid; rx[free_ch].vid=KT_LINK_VID; rx[free_ch].allow_new=0;
    Rx_Scan(free_ch);
    assert(rx[free_ch].allow_new==1 && rx[free_ch].state==RX_SCAN);
    puts("PASS duplicate bound UID already claimed by peer immediately allows new mic");
    /* Fast empty-channel skip via FAST_RSSI + split-band starting frequencies + bidirectional FINE. */
    Rx_Forget(0); Rx_Forget(1);
    assert(rx[0].frequency==630000U && rx[1].frequency==660000U);
    regs[0][0x209]=0x00; regs[0][0x20A]=135; regs[0][0x20C]=25; regs[0][0x20D]=35;
    uint32_t f0_before=rx[0].frequency;
    run(120);
    assert(rx[0].state==RX_SCAN && rx[0].frequency>=f0_before+1000U);
    /* Moderate spur (rssi=0x30) without pilot must NOT trigger FINE detour. */
    regs[0][0x209]=0x00; regs[0][0x20A]=185; regs[0][0x20C]=0x30; regs[0][0x20D]=40;
    run(140);
    assert(rx[0].state==RX_SCAN);
    /* High FAST_RSSI + RSSI (>=0x38) without pilot enters bidirectional FINE (+75 then -75 kHz). */
    uint32_t cand_f=rx[0].frequency;
    regs[0][0x20A]=200; regs[0][0x20C]=0x38; regs[0][0x20D]=40;
    run(140);
    assert(rx[0].state==RX_FINE && rx[0].fine_base>=cand_f);
    /* Stale BURST from before lock must be cleared and never hijack a newly locked channel. */
    Rx_Forget(0);
    g_kt1.burst_new=1; g_kt1.burst_data=(uint16_t)(0xA000U|(KT_LINK_OP_HOP<<8)|9U);
    air(0,0x1234,2); run(800);
    assert(rx[0].state==RX_LOCK && rx[0].uid==0x1234 && rx[0].idx==2 && !g_kt1.burst_new);
    /* Large frequency jump (>6MHz) in RX_RECOVER automatically promotes FastTune to FullTune. */
    g_kt1.freq_khz=686000;
    regs[0][0x209]=0x00; regs[0][0x20A]=135;
    rx[0].uid=0x1234; rx[0].vid=KT_LINK_VID; rx[0].idx=0;
    Rx_Scan(0); /* starts at idx=0 (table[0] ~632MHz -> >50MHz jump -> FullTune) */
    assert(rx[0].state==RX_RECOVER && !(regs[0][KT0656M_REG_SW_CFG8]&0x08U));
    /* High-SNR on-center carrier with slow pilot enters PAIR directly without detouring to FINE. */
    Rx_Forget(0);
    memset(&regs[0][0x248],0,8);
    regs[0][0x209]=0x00; regs[0][0x20A]=230; regs[0][0x20C]=0x55; regs[0][0x20D]=0xB0;
    run(80);
    assert(rx[0].state==RX_PAIR);
    /* RX_PAIR tolerates slow post-FullTune pilot re-acquire within 250ms grace window. */
    run(180);
    assert(rx[0].state==RX_PAIR);
    air(0,0x5678,4); run(600);
    assert(rx[0].state==RX_LOCK && rx[0].uid==0x5678 && rx[0].idx==4);
    puts("PASS split-band scan, FAST_RSSI fast-skip, spur rejection, PAIR grace and stale BURST clear");
    puts("ALL SOFTWARE FAULT-INJECTION TESTS PASSED");
    VirtualFree(flash,0,MEM_RELEASE);return 0;
}
