/* Application port of kt0656m_dev: independent receivers and unchanged air protocol.
 * RF PLL waits/calibration are staged in KT_Poll; all state deadlines are milliseconds. */
#include "rx_app.h"
#include "kt_async.h"
#include "kt_link_proto.h"
#include "rx_config.h"
#include "status_led.h"
#include "console.h"
#include <string.h>
RxChannel rx[2];
KT0656M_Dev *const rx_dev[2]={&g_kt1,&g_kt2};
uint8_t rx_amp_mode=2;
static uint32_t patch_due;
static uint8_t applied_volume[2]={255,255};
static uint8_t pending_binding_save;
static RxConfig persisted_config;
static int due(uint32_t now,uint32_t deadline) { return (int32_t)(now-deadline)>=0; }
const char *Rx_StateName(RxState state)
{
    static const char *const names[]={"PARK","BOOT","SCAN","FINE","PAIR","VERIFY","LOCK","HOLD","RECOVER","FIXED","OFF"};
    return state<=RX_OFF ? names[state] : "UNKNOWN";
}
void Rx_Event(unsigned ch,const char *event)
{ Console_Print("EVT ch=%u %s\r\n",ch+1U,event); }
static void state(unsigned ch,RxState next,uint32_t now)
{
    RxChannel *s=&rx[ch];
    if(s->state!=next) { s->state=next; Rx_Event(ch,Rx_StateName(next)); }
    s->since=now; s->confirms=0; s->misses=0;
}
static void audio_gate(unsigned ch)
{
    RxChannel *s=&rx[ch];
    uint8_t vol=(s->online && s->enabled && s->state==RX_LOCK && !s->busy && !s->local_mute && !s->remote_mute) ? s->volume:0;
    if (s->online && applied_volume[ch]!=vol) {
        if(KT0656M_SetVolume(rx_dev[ch],vol)==0) applied_volume[ch]=vol;
    }
}
static uint16_t wide_start(unsigned ch) { return ch ? 120U : 0U; }
static int tune(unsigned ch,uint32_t khz,uint8_t full,RxState next,uint32_t now)
{
    RxChannel *s=&rx[ch];
    KT0656M_Dev *d=rx_dev[ch];
    if (!full && next==RX_RECOVER) {
        int32_t prev=d->freq_khz;
        int32_t delta=(int32_t)khz-prev;
        if (prev<=0 || delta>6000 || delta<-6000) full=1;
    }
    /* Mute before changing PLL, including hops from a locked channel. */
    if (KT0656M_SetVolume(d,0)!=0 || KT_Start(d,khz,full,now)!=0) {
        KT_Cancel(d); s->busy=0; s->aux_ok=0; s->scan_stage=0;
        s->tune_errors++; state(ch,s->fixed?RX_FIXED:RX_HOLD,now);
        s->due=now+50U; return -1;
    }
    applied_volume[ch]=0; s->tune_target=khz; s->frequency=khz; s->busy=1; s->scan_stage=0;
    d->burst_new=0;
    state(ch,next,now); return 0;
}
static int claimed(unsigned ch,uint16_t uid)
{
    RxChannel *o=&rx[ch^1U];
    return o->enabled && o->uid==uid &&
        (o->state==RX_LOCK || o->state==RX_HOLD || o->state==RX_VERIFY);
}
static void scan_next(unsigned ch,uint32_t now)
{
    RxChannel *s=&rx[ch];
    s->aux_ok=0; s->remote_mute=0;
    if(s->uid && claimed(ch,s->uid)) { s->scan_index=16U; s->allow_new=1U; }
    uint32_t f;
    if(s->uid && s->scan_index<16U) {
        uint32_t table[16]; kt_link_build_table(s->uid,table);
        unsigned k=s->scan_index++;
        /* Follow TX downward hop order (kt_link_next_down) to stay within adjacent VCO bands. */
        unsigned index=(s->idx+16U-k)%16U;
        f=table[index];
        if(tune(ch,f,0,RX_RECOVER,now)!=0) s->due=now+50U;
    } else {
        if (s->wide_steps>=241U) { s->wide_steps=0; s->allow_new=1; }
        if (s->wide_index>=241U) s->wide_index=0;
        f=KT_LINK_BAND_LOW_KHZ+(uint32_t)s->wide_index*KT_LINK_SCAN_STEP_KHZ;
        s->wide_index=(uint16_t)((s->wide_index+1U)%241U);
        s->wide_steps++;
        if(tune(ch,f,0,RX_SCAN,now)!=0) s->due=now+50U;
    }
}
static void fine_step(unsigned ch,uint32_t now)
{
    static const int16_t offsets[4]={75,-75,125,-125};
    RxChannel *s=&rx[ch];
    while(s->fine_index<4U) {
        int32_t f=(int32_t)s->fine_base+offsets[s->fine_index++];
        if(f>=(int32_t)KT_LINK_BAND_LOW_KHZ && f<=(int32_t)KT_LINK_BAND_HIGH_KHZ) {
            if(tune(ch,(uint32_t)f,0,RX_FINE,now)!=0) scan_next(ch,now);
            return;
        }
    }
    scan_next(ch,now);
}
static int aux(unsigned ch,uint16_t a[4])
{
    return KT_AuxChecked(rx_dev[ch],a)==0 && kt_link_aux_verify(a);
}
static void park(unsigned ch,uint32_t now)
{
    RxChannel *s=&rx[ch]; KT_Cancel(rx_dev[ch]);
    /* Try to silence before marking the failed device offline. */
    (void)KT0656M_SetVolume(rx_dev[ch],0);
    s->online=0; rx_dev[ch]->online=0; s->busy=0; s->pilot=0; s->aux_ok=0;
    s->due=now+s->retry_ms; applied_volume[ch]=255;
    if(s->retry_ms<8000U) s->retry_ms*=2U;
    state(ch,RX_PARK,now);
}
static int init_one(unsigned ch)
{
    KT0656M_Dev *d=rx_dev[ch];
    uint32_t errors=d->io_errors;
    if(!KT0656M_PreInit(d) || !KT0656M_Init(d) || errors!=d->io_errors) { d->online=0; return -1; }
    /* These are runtime-independent bus transactions; all frequency waits follow asynchronously. */
    (void)KT0656M_SetVolume(d,0);
    return d->io_errors==errors ? 0:-1;
}
int Rx_Audio(uint32_t rate,unsigned bits)
{
    if(!((rate==96000U && bits==24U)||(rate==48000U && bits==16U))) return -1;
    for(unsigned i=0;i<2;i++) if(rx_dev[i]->online) (void)KT0656M_SetVolume(rx_dev[i],0);
    kt_audio_48k=rate==48000U;
    int result=0;
    /* Disable both serializers before changing either side's slot/clock format. */
    for(unsigned i=0;i<2;i++) if(rx_dev[i]->online)
        if(KT0656M_RegWrite(rx_dev[i],KT0656M_REG_SAI_INTERFACE_EN,4U)!=0) result=-1;
    for(int i=1;i>=0;i--) if(rx_dev[i]->online) {
        uint32_t errors=rx_dev[i]->io_errors;
        if(KT0656M_SaiInitDefault(rx_dev[i])!=0 || errors!=rx_dev[i]->io_errors) result=-1;
        applied_volume[i]=255;
    }
    if(result) for(unsigned i=0;i<2;i++) if(rx_dev[i]->online) park(i,HAL_GetTick());
    return result;
}
void Rx_Init(void)
{
    RxConfig c; int loaded=Config_Load(&c);
#if RX_BENCH_AMP_ON
    c.amp_mode=1U; /* Ignore a saved AUTO/OFF policy for this diagnostic image only. */
#endif
    persisted_config=c; pending_binding_save=0;
    led_brightness=c.brightness; rx_amp_mode=c.amp_mode; kt_audio_48k=c.audio_48k;
    memset(rx,0,sizeof(rx));
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_9,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_SET);
    HAL_Delay(12U);
    for(unsigned i=0;i<2;i++) {
        RxChannel *s=&rx[i];
        s->enabled=c.enabled[i]; s->volume=c.volume[i]; s->local_mute=c.mute[i];
        s->uid=c.vid[i]==KT_LINK_VID ? c.uid[i]:0; s->vid=s->uid ? c.vid[i]:0; s->idx=c.idx[i];
        s->identity_valid=1; s->noise_floor=148U; s->wide_index=wide_start(i); s->wide_steps=0;
        s->retry_ms=2000; s->online=init_one(i)==0; s->state=RX_BOOT;
        if(!s->online) park(i,HAL_GetTick());
    }
    (void)Rx_Audio(kt_audio_48k?48000U:96000U,kt_audio_48k?16U:24U);
    for(unsigned i=0;i<2;i++) {
        if(rx[i].online) (void)KT0656M_IntEnable(rx_dev[i]);
        if(!rx[i].enabled) state(i,RX_OFF,HAL_GetTick());
        else if(rx[i].online) scan_next(i,HAL_GetTick());
    }
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5|GPIO_PIN_12);
    HAL_NVIC_SetPriority(EXTI4_15_IRQn,2,0); HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
    Console_Print("OK init config=%s audio=%s\r\n",loaded==0?"saved":"defaults",Rx_AudioAvailable()?"ready":"no-master-clock");
#if RX_BENCH_AMP_ON
    Console_Print("OK AMP_TEST boot-default=on PA4=PDB; amp off still available\r\n");
#endif
}
static void channel_task(unsigned ch,uint32_t now)
{
    RxChannel *s=&rx[ch]; KT0656M_Dev *d=rx_dev[ch];
    if(!s->enabled) return;
    if(!s->online) {
        if(!due(now,s->due)) return;
        if(init_one(ch)!=0) { park(ch,HAL_GetTick()); return; }
        s->online=1; s->retry_ms=2000; s->io_streak=0;
        uint32_t errors=d->io_errors;
        (void)KT0656M_SaiInitDefault(d); (void)KT0656M_IntEnable(d);
        if(errors!=d->io_errors) { park(ch,HAL_GetTick()); return; }
        s->scan_index=0; s->wide_index=wide_start(ch); s->wide_steps=0; applied_volume[ch]=255;
        if(s->fixed) (void)tune(ch,s->frequency,1,RX_FIXED,HAL_GetTick());
        else scan_next(ch,HAL_GetTick());
        return;
    }
    if(s->busy) {
        int r=KT_Poll(d,now);
        if(r==0) return;
        s->busy=0;
        if(r<0) {
            s->tune_errors++; s->aux_ok=0;
            if(++s->io_streak>=3U) { park(ch,now); return; }
            if(s->fixed) { state(ch,RX_FIXED,now); s->due=now+1000U; }
            else scan_next(ch,now);
            return;
        }
        s->io_streak=0; s->since=now; s->scan_stage=0;
        s->due=now+((s->state==RX_SCAN || s->state==RX_FINE)?6U:(s->state==RX_RECOVER?10U:50U));
    }
    if(!due(now,s->due)) return;
    s->due=now+30U;
    uint8_t status=0;
    if(KT_ReadChecked(d,KT0656M_REG_TOP_STATUS0,&status)!=0) {
        s->pilot=0; s->aux_ok=0;
        if(++s->io_streak>=3U) park(ch,now);
        else { state(ch,s->fixed?RX_FIXED:RX_HOLD,now); audio_gate(ch); }
        return;
    }
    s->io_streak=0; s->pilot=!!(status & KT0656M_TOP_STA0_PILOT_DETECT_MSK); s->peak=status&15U;
    uint32_t errors=d->io_errors;
    if(d->irq_pending || s->state==RX_LOCK || s->state==RX_HOLD) KT0656M_ProcessInt(d);
    if(errors!=d->io_errors) { s->aux_ok=0; audio_gate(ch); return; }
    uint16_t a[4];
    switch(s->state) {
    case RX_SCAN: case RX_RECOVER: {
        uint8_t pkg_sync=!!(status & KT0656M_TOP_STA0_PKG_SYNC_MSK);
        if(s->scan_stage==0U) {
            if(s->pilot && pkg_sync) { s->pair_from_fine=0; (void)tune(ch,s->frequency,1,RX_PAIR,now); break; }
            uint8_t fr=0;
            int fr_ok=(KT_ReadChecked(d,KT0656M_REG_TOP_STATUS1,&fr)==0);
            if(fr_ok) s->fast_rssi=fr;
            uint8_t floor=s->noise_floor ? s->noise_floor : 148U;
            uint8_t thresh=(uint8_t)((floor+22U<=240U)?(floor+22U):240U);
            if(s->pilot || !fr_ok || fr>=thresh) {
                s->scan_stage=1U; s->due=now+50U; break;
            }
            if(fr>=100U && fr<=190U) s->noise_floor=(uint8_t)(((unsigned)floor*7U+fr)/8U);
            scan_next(ch,now); break;
        }
        int rs_ok=(KT_ReadChecked(d,KT0656M_REG_TOP_STATUS3,&s->rssi)==0 &&
                   KT_ReadChecked(d,KT0656M_REG_TOP_STATUS4,&s->snr)==0);
        if(s->pilot) {
            if(s->state==RX_RECOVER || pkg_sync || (rs_ok && s->rssi>=0x2AU && s->snr>=0x45U)) {
                s->pair_from_fine=0; (void)tune(ch,s->frequency,1,RX_PAIR,now); break;
            }
        }
        if(rs_ok && s->rssi>=0x38U && s->snr>=0x60U) {
            /* Strong high-SNR carrier on-center whose pilot detector needs >56ms to assert. */
            s->pair_from_fine=0; (void)tune(ch,s->frequency,1,RX_PAIR,now); break;
        }
        if(s->state==RX_SCAN && rs_ok && s->rssi>=0x38U) {
            s->fine_base=s->frequency; s->fine_index=0;
            fine_step(ch,now); break;
        }
        if(s->fast_rssi>=100U && s->fast_rssi<=190U) {
            uint8_t floor=s->noise_floor ? s->noise_floor : 148U;
            s->noise_floor=(uint8_t)(((unsigned)floor*7U+s->fast_rssi)/8U);
        }
        scan_next(ch,now); break;
    }
    case RX_FINE: {
        uint8_t pkg_sync=!!(status & KT0656M_TOP_STA0_PKG_SYNC_MSK);
        if(s->scan_stage==0U) {
            if(s->pilot && pkg_sync) { s->pair_from_fine=1; (void)tune(ch,s->frequency,1,RX_PAIR,now); break; }
            uint8_t fr=0;
            int fr_ok=(KT_ReadChecked(d,KT0656M_REG_TOP_STATUS1,&fr)==0);
            if(fr_ok) s->fast_rssi=fr;
            uint8_t floor=s->noise_floor ? s->noise_floor : 148U;
            uint8_t thresh=(uint8_t)((floor+14U<=240U)?(floor+14U):240U);
            if(s->pilot || !fr_ok || fr>=thresh) {
                s->scan_stage=1U; s->due=now+50U; break;
            }
            fine_step(ch,now); break;
        }
        int rs_ok=(KT_ReadChecked(d,KT0656M_REG_TOP_STATUS3,&s->rssi)==0 &&
                   KT_ReadChecked(d,KT0656M_REG_TOP_STATUS4,&s->snr)==0);
        if(s->pilot) {
            if(pkg_sync || (rs_ok && s->rssi>=0x2AU && s->snr>=0x45U)) {
                s->pair_from_fine=1; (void)tune(ch,s->frequency,1,RX_PAIR,now); break;
            }
        }
        if(rs_ok && s->rssi>=0x38U && s->snr>=0x60U) {
            s->pair_from_fine=1; (void)tune(ch,s->frequency,1,RX_PAIR,now); break;
        }
        fine_step(ch,now); break;
    }
    case RX_PAIR:
        if(!s->pilot && now-s->since>=250U && ++s->misses>=4U) {
            if(s->pair_from_fine) fine_step(ch,now); else scan_next(ch,now);
            break;
        }
        if(s->pilot) s->misses=0;
        if(aux(ch,a)) {
            if(!claimed(ch,a[0]) && (!s->uid || s->uid==a[0] || s->allow_new)) {
                uint32_t table[16]; kt_link_build_table(a[0],table);
                s->uid=a[0]; s->vid=a[1]; s->idx=kt_link_aux_c_idx(a[2]);
                s->identity_valid=0;
                if(s->frequency==table[s->idx]) {
                    d->burst_new=0;
                    state(ch,RX_VERIFY,now);
                    s->due=now+50U;
                    break;
                }
                if(tune(ch,table[s->idx],1,RX_VERIFY,now)!=0) scan_next(ch,now);
            } else {
                scan_next(ch,now);
            }
        } else if(!s->pair_from_fine && s->pilot && now-s->since>=320U) {
            /* Carrier has pilot but AUX failed: likely off-center beyond +/-60kHz AFC; center via FINE. */
            s->fine_base=s->frequency; s->fine_index=0;
            fine_step(ch,now);
        } else if(now-s->since>=1200U) {
            if(s->pair_from_fine) fine_step(ch,now); else scan_next(ch,now);
        }
        s->due=now+50U; break;
    case RX_VERIFY:
        if(s->pilot && aux(ch,a) && a[0]==s->uid && a[1]==s->vid &&
           kt_link_aux_c_idx(a[2])==s->idx && !claimed(ch,a[0])) {
            if(++s->confirms>=2U) {
                s->battery_mv=kt_link_aux_c_batt(a[2]); s->aux_ok=1; s->allow_new=0;
                s->identity_valid=1;
                d->burst_new=0;
                state(ch,RX_LOCK,now); pending_binding_save|=(uint8_t)(1U<<ch);
            }
        } else s->confirms=0;
        if(s->state==RX_VERIFY && now-s->since>=3000U) scan_next(ch,now);
        s->due=now+60U; break;
    case RX_LOCK:
        if(d->burst_new) {
            uint16_t b=d->burst_data; d->burst_new=0;
            if(kt_link_burst_valid(b)) {
                uint8_t op=kt_link_burst_op(b), arg=kt_link_burst_arg(b);
                if(op==KT_LINK_OP_MUTE_ON) s->remote_mute=1;
                else if(op==KT_LINK_OP_MUTE_OFF) s->remote_mute=0;
                else if(op==KT_LINK_OP_BYE) { state(ch,RX_HOLD,now); s->remote_mute=0; }
                else if((op==KT_LINK_OP_HOP || op==KT_LINK_OP_IDX_REPORT) && arg<16U && arg!=s->idx) {
                    uint32_t table[16]; kt_link_build_table(s->uid,table); s->idx=arg;
                    if(tune(ch,table[arg],0,RX_VERIFY,now)!=0) state(ch,RX_HOLD,now);
                }
            }
        }
        if(s->state!=RX_LOCK) break;
        if(!s->pilot) { if(++s->misses>=3U) state(ch,RX_HOLD,now); break; }
        s->misses=0;
        int valid_aux=aux(ch,a);
        if(valid_aux && a[0]==s->uid && a[1]==s->vid) {
            s->alien_misses=0;
            s->aux_ok=1; s->battery_mv=kt_link_aux_c_batt(a[2]);
            uint8_t idx=kt_link_aux_c_idx(a[2]);
            if(idx!=s->idx) {
                uint32_t table[16]; kt_link_build_table(s->uid,table); s->idx=idx;
                if(tune(ch,table[idx],0,RX_VERIFY,now)!=0) state(ch,RX_HOLD,now);
            }
        } else {
            s->aux_ok=0;
            if(valid_aux && ++s->alien_misses>=3U) state(ch,RX_HOLD,now);
        }
        s->due=now+100U; break;
    case RX_HOLD:
        if(s->pilot && aux(ch,a) && a[0]==s->uid && a[1]==s->vid) {
            /* Carrier return with the same checked identity recovers a lost MUTE_OFF.
             * A local console mute is independent and remains asserted. */
            s->remote_mute=0;
            state(ch,RX_VERIFY,now); s->aux_ok=0; break;
        }
        if(now-s->since>=(s->remote_mute?600000U:800U)) {
            s->remote_mute=0; s->scan_index=0; s->wide_index=wide_start(ch); s->wide_steps=0; scan_next(ch,now);
        }
        break;
    case RX_FIXED:
        s->aux_ok=aux(ch,a); /* A carrier in diagnostic mode is never reported as LOCK. */
        s->due=now+100U; break;
    default: scan_next(ch,now); break;
    }
    if(!s->busy && due(now,s->health_due)) {
        s->health_due=now+300U;
        (void)KT_ReadChecked(d,KT0656M_REG_TOP_STATUS3,&s->rssi);
        (void)KT_ReadChecked(d,KT0656M_REG_TOP_STATUS4,&s->snr);
    }
    audio_gate(ch);
}
void Rx_Task(uint32_t now)
{
    channel_task(0,now); channel_task(1,HAL_GetTick());
    now=HAL_GetTick();
    if(due(now,patch_due)) {
        patch_due=now+180U;
        for(unsigned i=0;i<2;i++) if(rx[i].online && !rx[i].busy) KT0656M_Patch(rx_dev[i]);
    }
    uint8_t on=rx_amp_mode==1U || (rx_amp_mode==2U &&
        ((rx[0].state==RX_LOCK && !rx[0].local_mute && !rx[0].remote_mute)||
         (rx[1].state==RX_LOCK && !rx[1].local_mute && !rx[1].remote_mute)));
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,on?GPIO_PIN_SET:GPIO_PIN_RESET);
    if(pending_binding_save && !rx[0].busy && !rx[1].busy) {
        RxConfig next=persisted_config;
        uint8_t changed=0;
        for(unsigned i=0;i<2;i++) if((pending_binding_save&(1U<<i)) && rx[i].identity_valid) {
            if(next.uid[i]!=rx[i].uid || next.vid[i]!=rx[i].vid) {
                next.uid[i]=rx[i].uid; next.vid[i]=rx[i].vid; next.idx[i]=rx[i].idx; changed=1;
            }
        }
        pending_binding_save=0;
        /* Automatic binding commits never persist unrelated unsaved console settings. */
        if(changed && Config_Save(&next)==0) persisted_config=next;
        else if(changed) Console_Print("ERR binding-save; use save to retry\r\n");
    }
}
int Rx_Scan(unsigned ch)
{
    if(ch>=2U || !rx[ch].enabled) return -1;
    RxChannel *s=&rx[ch]; KT_Cancel(rx_dev[ch]); s->busy=0; s->fixed=0; s->scan_index=0;
    rx_dev[ch]->burst_new=0;
    s->wide_index=wide_start(ch); s->wide_steps=0;
    if(s->online) scan_next(ch,HAL_GetTick());
    return 0;
}
int Rx_Frequency(unsigned ch,uint32_t khz)
{
    if(ch>=2U || !rx[ch].enabled || !rx[ch].online || khz<630000U || khz>690000U) return -1;
    rx[ch].fixed=1; return tune(ch,khz,1,RX_FIXED,HAL_GetTick());
}
void Rx_SetVolume(unsigned ch,uint8_t v) { if(ch<2U && v<=31U) { rx[ch].volume=v; audio_gate(ch); } }
void Rx_SetMute(unsigned ch,uint8_t v) { if(ch<2U) { rx[ch].local_mute=!!v; audio_gate(ch); } }
void Rx_Enable(unsigned ch,uint8_t enable)
{
    if(ch>=2U) return;
    rx[ch].enabled=!!enable;
    if(enable) { if(!rx[ch].online) rx[ch].due=HAL_GetTick(); else (void)Rx_Scan(ch); }
    else { KT_Cancel(rx_dev[ch]); rx[ch].busy=0; state(ch,RX_OFF,HAL_GetTick()); audio_gate(ch); }
}
void Rx_Forget(unsigned ch)
{
    if(ch>=2U) return;
    rx[ch].uid=0; rx[ch].vid=0; rx[ch].idx=0; (void)Rx_Scan(ch);
    rx[ch].identity_valid=1;
}
int Rx_Save(void)
{
    RxConfig c; memset(&c,0,sizeof(c));
    for(unsigned i=0;i<2;i++) {
        c.uid[i]=rx[i].identity_valid?rx[i].uid:persisted_config.uid[i];
        c.vid[i]=rx[i].identity_valid?rx[i].vid:persisted_config.vid[i];
        c.idx[i]=rx[i].identity_valid?rx[i].idx:persisted_config.idx[i];
        c.volume[i]=rx[i].volume; c.mute[i]=rx[i].local_mute; c.enabled[i]=rx[i].enabled;
    }
    c.brightness=led_brightness; c.amp_mode=rx_amp_mode; c.audio_48k=kt_audio_48k;
    int result=Config_Save(&c);
    if(!result) persisted_config=c;
    return result;
}
void Rx_Defaults(void)
{
    for(unsigned i=0;i<2;i++) { Rx_Forget(i); Rx_SetVolume(i,31); Rx_SetMute(i,0); Rx_Enable(i,1); }
    led_brightness=32; rx_amp_mode=2; (void)Rx_Audio(96000,24);
}
uint8_t Rx_AudioAvailable(void) { return rx[0].online && g_kt1.online; }
