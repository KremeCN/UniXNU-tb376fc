// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure-Integer C11 Bluetooth HFP mSBC (16 kHz Wideband Speech) Codec
// & Sliding H2 Synchronizer (0 FP/SIMD, 0 heap, 0 writable static __DATA).
// Bridges Apple 24A446 bluetoothd/BTAudioHALPlugin (16 kHz 16-bit LE Linear PCM, 240 B/7.5 ms)
// <-> Qualcomm WCN7750 Orne Transparent eSCO (H2 + 57 B mSBC + 1 B pad = 60 B/7.5 ms).
#ifndef TB376FC_BT_MSBC_H
#define TB376FC_BT_MSBC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TB376FC_BT_MSBC_FRAME_BYTES     57u
#define TB376FC_BT_MSBC_H2_PKT_BYTES    60u
#define TB376FC_BT_MSBC_PCM_SAMPLES     120u
#define TB376FC_BT_MSBC_PCM_BYTES       240u
#define TB376FC_BT_MSBC_RX_RING_CAP     128u

/* Return codes for tb376fc_bt_msbc_rx_push_and_decode() (BT-HFP-01):
 *   TB376FC_BT_MSBC_RX_NEED_MORE (-1): partial EV3 fragment (<60 B window); do NOT emit PCM/PLC
 *   TB376FC_BT_MSBC_RX_PLC       ( 0): full 60 B air window lost/corrupt; 240 B PLC written
 *   TB376FC_BT_MSBC_RX_DECODED   ( 1): valid H2+mSBC frame decoded; 240 B PCM written */
#define TB376FC_BT_MSBC_RX_NEED_MORE    (-1)
#define TB376FC_BT_MSBC_RX_PLC          (0)
#define TB376FC_BT_MSBC_RX_DECODED      (1)

typedef struct Tb376fcBtMsbcState {
    int32_t  enc_x[80];
    int32_t  dec_v[160];
    uint8_t  tx_pcm_buf[TB376FC_BT_MSBC_PCM_BYTES];
    uint16_t tx_pcm_len;
    uint8_t  tx_h2_seq;
    uint8_t  dec_synced;
    uint8_t  rx_ring[TB376FC_BT_MSBC_RX_RING_CAP];
    uint16_t rx_ring_len;
    int16_t  last_plc_sample;
    uint8_t  last_rx_sf0;
    uint8_t  rx_air_accum;   /* Accumulated air bytes toward current 60 B mSBC window (EV3 reassembly) */
    uint8_t  rx_slot_bytes;  /* Expected air SCO RX packet length (0 -> 60 B 2-EV3; 30 B EV3) */
    uint8_t  reserved_pad;
    uint32_t enc_frames;
    uint32_t dec_ok;
    uint32_t dec_plc;
    uint32_t dec_resync;
    uint32_t rx_peak_abs;
    uint32_t tx_peak_abs;
} Tb376fcBtMsbcState;

/* Reset filterbanks, H2 sequencer, sliding RX ring, and diagnostics counters. */
void tb376fc_bt_msbc_reset(Tb376fcBtMsbcState *st);

/* Compute Bluetooth A2DP/HFP CRC-8 (poly 0x1D, init 0x0F) over mSBC header+scale_factors. */
uint8_t tb376fc_bt_msbc_crc8(const uint8_t frame57[TB376FC_BT_MSBC_FRAME_BYTES]);

/* Encode 120 samples (240 B, 16-bit signed LE mono 16 kHz PCM) into 57 B mSBC frame. */
void tb376fc_bt_msbc_encode_frame(
    Tb376fcBtMsbcState *st,
    const uint8_t pcm240[TB376FC_BT_MSBC_PCM_BYTES],
    uint8_t out57[TB376FC_BT_MSBC_FRAME_BYTES]);

/* Encode 240 B PCM into a 60 B H2+mSBC+pad packet (01 {08|38|C8|F8} AD 00 00 ... 00). */
void tb376fc_bt_msbc_encode_h2(
    Tb376fcBtMsbcState *st,
    const uint8_t pcm240[TB376FC_BT_MSBC_PCM_BYTES],
    uint8_t out60[TB376FC_BT_MSBC_H2_PKT_BYTES]);

/* Decode a validated 57 B mSBC frame into 240 B 16-bit signed LE PCM.
 * Returns 1 on valid syncword+CRC8, 0 on error (out_pcm240 untouched). */
int tb376fc_bt_msbc_decode_frame(
    Tb376fcBtMsbcState *st,
    const uint8_t frame57[TB376FC_BT_MSBC_FRAME_BYTES],
    uint8_t out_pcm240[TB376FC_BT_MSBC_PCM_BYTES]);

/* Emit a clean 240 B PLC frame (smooth exponential decay to silence, zero static). */
void tb376fc_bt_msbc_plc_frame(
    Tb376fcBtMsbcState *st,
    uint8_t out_pcm240[TB376FC_BT_MSBC_PCM_BYTES]);

/* Push one controller SCO RX packet (60 B 2-EV3 or 30 B EV3 fragment) into sliding H2+mSBC
 * synchronizer. Returns:
 *   TB376FC_BT_MSBC_RX_DECODED   ( 1): valid frame decoded -> 240 B PCM in out_pcm240
 *   TB376FC_BT_MSBC_RX_PLC       ( 0): 60 B air window lost/corrupt -> 240 B PLC in out_pcm240
 *   TB376FC_BT_MSBC_RX_NEED_MORE (-1): partial EV3 fragment buffered -> caller MUST NOT emit */
int tb376fc_bt_msbc_rx_push_and_decode(
    Tb376fcBtMsbcState *st,
    const uint8_t *rx_bytes,
    uint32_t rx_len,
    uint8_t psf,
    uint8_t out_pcm240[TB376FC_BT_MSBC_PCM_BYTES]);

/* Apply pure-integer +7.5 dB (2.375x) soft-knee uplink gain with gentle ceiling limiter
 * in-place to num_samples 16-bit signed LE PCM samples; returns post-gain peak magnitude. */
uint32_t tb376fc_bt_pcm16_apply_uplink_gain(
    uint8_t *pcm,
    uint32_t num_samples);

/* Apply pure-integer +7.5 dB (2.375x) soft-knee uplink gain with gentle ceiling limiter
 * in-place to 120 decoded 16-bit LE PCM samples; returns post-gain peak magnitude. */
uint32_t tb376fc_bt_msbc_apply_uplink_gain(
    uint8_t pcm240[TB376FC_BT_MSBC_PCM_BYTES]);

#ifdef __cplusplus
}
#endif

#endif /* TB376FC_BT_MSBC_H */
