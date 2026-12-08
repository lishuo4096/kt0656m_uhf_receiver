#ifndef RX_CONFIG_H
#define RX_CONFIG_H
#include <stdint.h>
typedef struct {
    uint16_t uid[2], vid[2];
    uint8_t idx[2], volume[2], mute[2], enabled[2];
    uint8_t brightness, amp_mode, audio_48k, reserved;
} RxConfig;
int Config_Load(RxConfig *config);
int Config_Save(const RxConfig *config);
void Config_Defaults(RxConfig *config);
#endif
