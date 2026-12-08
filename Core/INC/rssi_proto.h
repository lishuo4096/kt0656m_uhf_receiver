#ifndef RSSI_PROTO_H
#define RSSI_PROTO_H
#include <stdint.h>

/* Compact 16-byte binary telemetry frame (RX -> PC over UART4 TX DMA @ 460800 8N1).
 * Transmitted only while at least one receiver channel is in RX_LOCK.
 * Uses KT0656M ordinary RSSI (reg 0x020C, ~1 dB/step) and SNR (reg 0x020D), NOT FAST_RSSI. */
#define RSSI_STREAM_BAUD        460800UL
#define RSSI_FRAME_SIZE         16U
#define RSSI_SYNC0              0xAAU
#define RSSI_SYNC1              0x55U
#define RSSI_PROTO_VER          0x01U

#define RSSI_FLAG_CH1_LOCK      (1U << 0)
#define RSSI_FLAG_CH2_LOCK      (1U << 1)
#define RSSI_FLAG_CH1_PILOT     (1U << 2)
#define RSSI_FLAG_CH2_PILOT     (1U << 3)
#define RSSI_FLAG_CH1_AUX       (1U << 4)
#define RSSI_FLAG_CH2_AUX       (1U << 5)
#define RSSI_FLAG_CH1_MUTE      (1U << 6)
#define RSSI_FLAG_CH2_MUTE      (1U << 7)

/* 5-byte host -> RX control packet: [0x55, 0xAA, cmd, arg, (cmd ^ arg ^ 0xA5)] */
#define RSSI_CMD_SIZE           5U
#define RSSI_CMD_SYNC0          0x55U
#define RSSI_CMD_SYNC1          0xAAU
#define RSSI_CMD_SET_PERIOD_5MS 0x01U /* arg = period_ms / 5 (clamped 3..50 -> 15..250 ms) */
#define RSSI_CMD_RESCAN         0x02U /* arg = 0: all, 1: ch1, 2: ch2 */
#define RSSI_CMD_FORGET_ALL     0x03U /* arg = 0 */

static inline uint8_t rssi_crc8(const uint8_t *data, unsigned len)
{
    uint8_t crc = 0x00U;
    for (unsigned i = 0; i < len; ++i) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8U; ++b) {
            crc = (uint8_t)((crc & 0x80U) ? (((unsigned)crc << 1) ^ 0x07U) : ((unsigned)crc << 1));
        }
    }
    return crc;
}

static inline uint8_t rssi_cmd_chk(uint8_t cmd, uint8_t arg)
{
    return (uint8_t)(cmd ^ arg ^ 0xA5U);
}

#endif
