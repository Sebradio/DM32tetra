// SPDX-License-Identifier: GPL-3.0-or-later
// Tools > TETRAPOL: live status & tuning screen for Baofeng DM-32UV
// (integer-only PAS 0001-2 + RP-CELP 6 kbps on HR_C7000 32 kHz wide discriminator).
#include "config.h"
#if CONFIG_TETRAPOL
#include <stdio.h>
#include <string.h>
#include "ui_nav.h"
#include "ui_app.h"
#include "ui_screens.h"
#include "fmt.h"
#include "gfx.h"
#include "tetrapol/radio_tetrapol.h"
#include "tetrapol/Tetrapol.h"

static uint32_t tp_hz = 390000000u;
static bool tp_follow = true;
static bool tp_skip_enc = true;
static bool tp_audio = false;
static uint8_t tp_plan = TETRAPOL_PLAN_INPT_10K;

static const char *const kPlanNames[TETRAPOL_PLAN_COUNT] = {
	"INPT 10k", "UHF 12.5k", "400 12.5k"
};

static uint32_t tp_step_hz(void)
{
	return (tp_plan == TETRAPOL_PLAN_INPT_10K) ? 10000u : 12500u;
}

static void tp_enter(void)
{
	const radio_view_t *v = ui_view();
	if (v != NULL && v->ch.rx_hz >= 300000000u && v->ch.rx_hz <= 520000000u)
		tp_hz = v->ch.rx_hz;
	tp_audio = false;
	radio_tetrapol_begin(tp_hz);
	radio_tetrapol_set_follow(tp_follow);
	radio_tetrapol_set_skip_enc(tp_skip_enc);
	radio_tetrapol_set_band_plan(tp_plan);
}

static void tp_draw(void)
{
	const font_t *sm = ui_layout.small;
	int y, gap = sm->h + 2;
	char buf[48];
	tetrapolStatus_t st;
	radio_tetrapol_diag_t dg;
	radio_tetrapol_get_status(&st);
	radio_tetrapol_get_diag(&dg);

	gfx_clear(ui_col.bg);
	y = ui_draw_top(ui_view(), &ui_st, "TETRAPOL",
			st.synced ? "SYNC" : (st.following ? "TCH" : "RX")) + 2;

	uint32_t hz = st.activeFreqHz ? st.activeFreqHz : tp_hz;
	snprintf(buf, sizeof buf, "%lu.%05lu MHz  %s",
		 (unsigned long)(hz / 1000000u),
		 (unsigned long)((hz % 1000000u) / 10u),
		 kPlanNames[tp_plan % TETRAPOL_PLAN_COUNT]);
	gfx_text(sm, 0, y, buf, ui_col.fg);
	y += gap;

	snprintf(buf, sizeof buf, "SCR:%d %s %s",
		 (int)st.scr,
		 tp_follow ? "SUIV:ON" : "SUIV:OFF",
		 tp_audio ? "AUD:ON" : "AUD:OFF");
	gfx_text(sm, 0, y, buf, tp_audio ? ui_col.rx : ui_col.dim);
	y += gap;

	snprintf(buf, sizeof buf, "GRP:%u CH:%u %s",
		 (unsigned)st.activeGroup,
		 (unsigned)st.activeChannel,
		 st.encrypted ? "CHIFFRE" : (st.voiceActive ? "VOIX" : "VEILLE"));
	gfx_text(sm, 0, y, buf, st.encrypted ? ui_col.warn : (st.voiceActive ? ui_col.rx : ui_col.fg));
	y += gap;

	if (st.lastCaller[0] != '\0') {
		tetrapolRfsiInfo_t info;
		if (tetrapol_decodeRfsi(st.lastCaller, &info) && info.valid) {
			snprintf(buf, sizeof buf, "%s %s", info.deptCode, info.fleet);
			gfx_text(sm, 0, y, buf, ui_col.fg);
			y += gap;
			snprintf(buf, sizeof buf, "%s #%s", info.vehicle, info.unit);
			gfx_text(sm, 0, y, buf, ui_col.rx);
			y += gap;
		} else {
			snprintf(buf, sizeof buf, "ID: %s", st.lastCaller);
			gfx_text(sm, 0, y, buf, ui_col.fg);
			y += gap;
		}
	} else {
		gfx_text(sm, 0, y, "ID: ---", ui_col.dim);
		y += gap;
	}

	snprintf(buf, sizeof buf, "OK:%lu BAD:%lu V:%lu",
		 (unsigned long)st.goodFrames,
		 (unsigned long)st.badFrames,
		 (unsigned long)st.voiceFrames);
	gfx_text(sm, 0, y, buf, ui_col.dim);
	y += gap;

	if (dg.err != 0u) {
		static const char *const errs[5] = { "OK", "NO_BB", "NO_MEM", "NO_WIDE", "NO_TASK" };
		snprintf(buf, sizeof buf, "ERR:%s  T:%lu", errs[dg.err < 5u ? dg.err : 0u], (unsigned long)st.tsduCount);
		gfx_text(sm, 0, y, buf, ui_col.warn);
	} else {
		if (tp_audio) {
			snprintf(buf, sizeof buf, "PK:%u PCM:%u F:%lu",
				 (unsigned)dg.wide_peak,
				 (unsigned)dg.pcm_peak,
				 (unsigned long)dg.fifo_pushes);
		} else {
			snprintf(buf, sizeof buf, "32k:%luk PK:%u PCM:%u",
				 (unsigned long)(dg.wide_samples / 1000u),
				 (unsigned)dg.wide_peak,
				 (unsigned)dg.pcm_peak);
		}
		gfx_text(sm, 0, y, buf, dg.wide_samples ? ui_col.rx : ui_col.warn);
	}

	ui_draw_hint("U/D:Fr OK:Suiv 1:Pl 2:Ch 3:Aud", false);
}

static bool tp_key(const input_event_t *ev)
{
	if (ev->gesture != GESTURE_PRESS)
		return false;
	if (ev->action == ACT_NAV_UP || ev->action == ACT_NAV_DOWN) {
		uint32_t step = tp_step_hz();
		if (ev->action == ACT_NAV_UP)
			tp_hz += step;
		else if (tp_hz > step)
			tp_hz -= step;
		radio_tetrapol_select(tp_hz);
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_SELECT) {
		tp_follow = !tp_follow;
		radio_tetrapol_set_follow(tp_follow);
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_1) {
		tp_plan = (uint8_t)((tp_plan + 1u) % TETRAPOL_PLAN_COUNT);
		radio_tetrapol_set_band_plan(tp_plan);
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_2) {
		tp_skip_enc = !tp_skip_enc;
		radio_tetrapol_set_skip_enc(tp_skip_enc);
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_3) {
		tp_audio = !tp_audio;
		radio_tetrapol_set_audio(tp_audio);
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_BACK) {
		radio_tetrapol_end();
		ui_pop();
		return true;
	}
	return false;
}

const ui_scr_def_t ui_tetrapol_screen = {
	.name = "tetrapol", .flags = SF_FIELD, .draw = tp_draw, .key = tp_key, .enter = tp_enter,
};

void ui_tetrapol_open(void)
{
	ui_push(SCR_TETRAPOL, 0);
}

#endif // CONFIG_TETRAPOL
