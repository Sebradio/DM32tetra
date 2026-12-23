// SPDX-License-Identifier: GPL-3.0-or-later
// TETRAPOL receive on the DM-32UV (ported from Retevis-C62-Ultra62).
#ifndef RADIO_TETRAPOL_H
#define RADIO_TETRAPOL_H

#include "config.h"
#if CONFIG_TETRAPOL
#include <stdbool.h>
#include <stdint.h>
#include "tetrapol/Tetrapol.h"

typedef struct {
    uint32_t wide_samples;   /* total 32 kHz samples received from HR_C7000 */
    uint32_t fifo_pushes;    /* 32-sample chunks pushed directly to C7_PROMPT_FIFO */
    uint32_t wide_drops;     /* samples dropped due to WIDE_RING overflow */
    uint32_t hw_gaps;        /* gap==true events reported by HR_C7000 rx_wide */
    uint16_t wide_peak;      /* recent peak absolute sample amplitude */
    uint16_t pcm_peak;       /* peak decoded RP-CELP sample */
    uint8_t  err;            /* 0=OK, 1=NO_BB, 2=NO_MEM, 3=WIDE_FAIL, 4=NO_TASK */
    bool     running;
    bool     audio_en;
} radio_tetrapol_diag_t;

bool radio_tetrapol_begin(uint32_t hz);
void radio_tetrapol_select(uint32_t hz);
void radio_tetrapol_end(void);
bool radio_tetrapol_running(void);
bool radio_tetrapol_streaming(void);
uint32_t radio_tetrapol_hz(void);

void radio_tetrapol_set_follow(bool en);
void radio_tetrapol_set_skip_enc(bool en);
void radio_tetrapol_set_band_plan(uint8_t plan);
void radio_tetrapol_set_audio(bool en);
void radio_tetrapol_get_status(tetrapolStatus_t *st);
void radio_tetrapol_get_diag(radio_tetrapol_diag_t *d);

bool radio_tetrapol_requested(void);

#endif // CONFIG_TETRAPOL
#endif
