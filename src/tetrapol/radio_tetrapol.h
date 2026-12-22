// SPDX-License-Identifier: GPL-3.0-or-later
// TETRAPOL receive on the DM-32UV (ported from Retevis-C62-Ultra62).
#ifndef RADIO_TETRAPOL_H
#define RADIO_TETRAPOL_H

#include "config.h"
#if CONFIG_TETRAPOL
#include <stdbool.h>
#include <stdint.h>
#include "tetrapol/Tetrapol.h"

bool radio_tetrapol_begin(uint32_t hz);
void radio_tetrapol_select(uint32_t hz);
void radio_tetrapol_end(void);
bool radio_tetrapol_running(void);
bool radio_tetrapol_streaming(void);
uint32_t radio_tetrapol_hz(void);

void radio_tetrapol_set_follow(bool en);
void radio_tetrapol_set_skip_enc(bool en);
void radio_tetrapol_set_band_plan(uint8_t plan);
void radio_tetrapol_get_status(tetrapolStatus_t *st);

bool radio_tetrapol_requested(void);

#endif // CONFIG_TETRAPOL
#endif
