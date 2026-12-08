#ifndef RX_APP_H
#define RX_APP_H
#include <stdint.h>
#include "kt0656m_driver.h"
typedef enum { RX_PARK, RX_BOOT, RX_SCAN, RX_FINE, RX_PAIR, RX_VERIFY,
               RX_LOCK, RX_HOLD, RX_RECOVER, RX_FIXED, RX_OFF } RxState;
typedef struct {
    RxState state;
    uint16_t uid, vid, battery_mv;
    uint32_t frequency, since, due, health_due, tune_errors;
    uint8_t online, enabled, volume, local_mute, remote_mute;
    uint8_t pilot, rssi, snr, peak, idx, aux_ok, busy;
    uint8_t scan_index, fine_index, confirms, misses, io_streak, allow_new;
    uint8_t fast_rssi, scan_stage, noise_floor, pair_from_fine;
    uint16_t wide_index, wide_steps;
    uint32_t fine_base, tune_target, retry_ms;
    uint8_t fixed, alien_misses, identity_valid;
} RxChannel;
extern RxChannel rx[2];
extern KT0656M_Dev *const rx_dev[2];
extern uint8_t rx_amp_mode;
void Rx_Init(void);
void Rx_Task(uint32_t now);
int Rx_Scan(unsigned ch);
int Rx_Frequency(unsigned ch, uint32_t khz);
void Rx_Forget(unsigned ch);
void Rx_Enable(unsigned ch, uint8_t enable);
int Rx_Audio(uint32_t rate, unsigned bits);
int Rx_Save(void);
void Rx_Defaults(void);
const char *Rx_StateName(RxState state);
uint8_t Rx_AudioAvailable(void);
void Rx_Event(unsigned ch, const char *event);
void Rx_SetVolume(unsigned ch, uint8_t volume);
void Rx_SetMute(unsigned ch, uint8_t mute);
#endif
