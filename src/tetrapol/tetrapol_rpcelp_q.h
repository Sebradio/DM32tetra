/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Fixed-point (integer-only, zero-float, zero-malloc) TETRAPOL 6 kbps
 * RP-CELP speech decoder for C-SKY CK803S (Baofeng DM-32UV / no FPU).
 *
 * Adapted from OpenRTX Retevis-C62-Ultra62 TetrapolRpcelp.c and
 * TenGbps/rp-celp.
 *
 * Input : 120 unpacked voice bits (voice1[0..19] followed by voice2[0..99])
 * Output: 160 signed 16-bit PCM samples at 8000 Hz (20 ms frame)
 */

#ifndef TETRAPOL_RPCELP_Q_H
#define TETRAPOL_RPCELP_Q_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TETRAPOL_FRAME_SAMPLES 160u

/* Compact state (~2.4 KB total, vs ~4.35 KB for the float version:
 * tab2 history is unnecessary since only the current 160-sample frame is read). */
typedef struct {
    int32_t tab[160 * 3];                    /* Excitation / LTP history (scale 6.4e6) */
    int32_t oldLarQ15[10];                   /* Previous frame LAR (Q15) */
    int32_t stVQ[11];                        /* Short-term lattice filter state */
    int32_t agcPeaks[25];                    /* 500 ms peak window */
    uint32_t agcGainQ20;                     /* Current AGC gain in Q20 */
    uint8_t agcPos;                          /* Ring cursor in agcPeaks */
    int16_t lastPcm[TETRAPOL_FRAME_SAMPLES]; /* Last decoded frame for PLC */
} tetrapolRpcelpQ_t;

void tetrapol_rpcelpQ_reset(tetrapolRpcelpQ_t *st);

void tetrapol_rpcelpQ_decode(tetrapolRpcelpQ_t *st,
                             const uint8_t voiceBits[120],
                             int16_t pcmOut[TETRAPOL_FRAME_SAMPLES]);

void tetrapol_rpcelpQ_conceal(tetrapolRpcelpQ_t *st,
                              int16_t pcmOut[TETRAPOL_FRAME_SAMPLES],
                              uint8_t lostRun);

#ifdef __cplusplus
}
#endif

#endif /* TETRAPOL_RPCELP_Q_H */
