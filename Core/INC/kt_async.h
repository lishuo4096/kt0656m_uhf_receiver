#ifndef KT_ASYNC_H
#define KT_ASYNC_H
#include "kt0656m_driver.h"
int KT_ReadChecked(KT0656M_Dev *dev, uint16_t reg, uint8_t *value);
int KT_AuxChecked(KT0656M_Dev *dev, uint16_t aux[4]);
int KT_Start(KT0656M_Dev *dev, uint32_t khz, uint8_t full, uint32_t now);
int KT_Poll(KT0656M_Dev *dev, uint32_t now); /* 0 busy, 1 done, negative error */
void KT_Cancel(KT0656M_Dev *dev);
extern uint8_t kt_audio_48k;
#endif
