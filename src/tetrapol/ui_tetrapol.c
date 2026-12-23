// SPDX-License-Identifier: GPL-3.0-or-later
// Tools > TETRAPOL: live status & manual audio tuning screen for Baofeng DM-32UV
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

static uint8_t tp_settle_idx = 3u;  /* 200 us */
static uint8_t tp_poll_idx = 1u;    /* 200 us */
static const uint16_t kSettleVals[5] = { 20u, 60u, 120u, 200u, 350u };
static const uint16_t kPollVals[4]   = { 150u, 200u, 300u, 500u };
static const char *const kModes[3]   = { "LIN", "ZOH", "TON" };
static const char *const kGains[4]   = { "0.5", "1", "2", "4" };
static const char *const kBytes[3]   = { "LE", "BE", "INV" };
static const char *const kPlanNames[TETRAPOL_PLAN_COUNT] = {
	"INPT 10k", "UHF 12.5k", "400 12.5k"
};

static radio_tetrapol_audio_cfg_t tp_acfg = {
	.upsamp    = 4u,
	.mode      = 0u,
	.settle_us = 200u,
	.poll_us   = 200u,
	.gain_idx  = 1u,
	.byte_mode = 0u,
};

static uint32_t tp_step_hz(void)
{
	return (tp_plan == TETRAPOL_PLAN_INPT_10K) ? 10000u : 12500u;
}

static void tp_apply_acfg(void)
{
	tp_acfg.settle_us = kSettleVals[tp_settle_idx % 5u];
	tp_acfg.poll_us   = kPollVals[tp_poll_idx % 4u];
	radio_tetrapol_set_audio_cfg(&tp_acfg);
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
	tp_apply_acfg();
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
	snprintf(buf, sizeof buf, "%lu.%05lu %s",
		 (unsigned long)(hz / 1000000u),
		 (unsigned long)((hz % 1000000u) / 10u),
		 kPlanNames[tp_plan % TETRAPOL_PLAN_COUNT]);
	gfx_text(sm, 0, y, buf, ui_col.fg);
	y += gap;

	snprintf(buf, sizeof buf, "SCR:%d %s %s",
		 (int)st.scr,
		 tp_follow ? "SUIV:ON" : "SUIV:OF",
		 tp_audio ? "AUD:ON" : "AUD:OF");
	gfx_text(sm, 0, y, buf, tp_audio ? ui_col.rx : ui_col.dim);
	y += gap;

	snprintf(buf, sizeof buf, "x%u %s S%u P%u G%s %s",
		 (unsigned)tp_acfg.upsamp,
		 kModes[tp_acfg.mode % 3u],
		 (unsigned)tp_acfg.settle_us,
		 (unsigned)tp_acfg.poll_us,
		 kGains[tp_acfg.gain_idx % 4u],
		 kBytes[tp_acfg.byte_mode % 3u]);
	gfx_text(sm, 0, y, buf, tp_acfg.mode == 2u ? ui_col.warn : ui_col.rx);
	y += gap;

	snprintf(buf, sizeof buf, "G:%u C:%u %s",
		 (unsigned)st.activeGroup,
		 (unsigned)st.activeChannel,
		 st.encrypted ? "CHIFFRE" : (st.voiceActive ? "VOIX" : "VEILLE"));
	gfx_text(sm, 0, y, buf, st.encrypted ? ui_col.warn : (st.voiceActive ? ui_col.rx : ui_col.fg));
	y += gap;

	if (st.lastCaller[0] != '\0') {
		tetrapolRfsiInfo_t info;
		if (tetrapol_decodeRfsi(st.lastCaller, &info) && info.valid) {
			snprintf(buf, sizeof buf, "%s %s #%s", info.deptCode, info.vehicle, info.unit);
			gfx_text(sm, 0, y, buf, ui_col.rx);
		} else {
			snprintf(buf, sizeof buf, "ID: %s", st.lastCaller);
			gfx_text(sm, 0, y, buf, ui_col.fg);
		}
	} else {
		gfx_text(sm, 0, y, "ID: ---", ui_col.dim);
	}
	y += gap;

	snprintf(buf, sizeof buf, "OK:%lu BAD:%lu V:%lu",
		 (unsigned long)st.goodFrames,
		 (unsigned long)st.badFrames,
		 (unsigned long)st.voiceFrames);
	gfx_text(sm, 0, y, buf, ui_col.dim);
	y += gap;

	if (dg.err != 0u) {
		static const char *const errs[5] = { "OK", "NO_BB", "NO_MEM", "NO_WIDE", "NO_TASK" };
		snprintf(buf, sizeof buf, "ERR:%s", errs[dg.err < 5u ? dg.err : 0u]);
		gfx_text(sm, 0, y, buf, ui_col.warn);
	} else {
		snprintf(buf, sizeof buf, "DR:%lu+%lu F:%lu",
			 (unsigned long)dg.wide_drops,
			 (unsigned long)dg.hw_gaps,
			 (unsigned long)dg.fifo_pushes);
		gfx_text(sm, 0, y, buf, (dg.wide_drops || dg.hw_gaps) ? ui_col.warn : ui_col.rx);
	}

	ui_draw_hint("3:Aud 4:xN 5:Md 6:St 7:G 8:By 9:Pl", false);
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
	if (ev->action == ACT_DIGIT_4) {
		tp_acfg.upsamp = (uint8_t)((tp_acfg.upsamp % 4u) + 1u);
		tp_apply_acfg();
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_5) {
		tp_acfg.mode = (uint8_t)((tp_acfg.mode + 1u) % 3u);
		tp_apply_acfg();
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_6) {
		tp_settle_idx = (uint8_t)((tp_settle_idx + 1u) % 5u);
		tp_apply_acfg();
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_7) {
		tp_acfg.gain_idx = (uint8_t)((tp_acfg.gain_idx + 1u) % 4u);
		tp_apply_acfg();
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_8) {
		tp_acfg.byte_mode = (uint8_t)((tp_acfg.byte_mode + 1u) % 3u);
		tp_apply_acfg();
		ui_dirty();
		return true;
	}
	if (ev->action == ACT_DIGIT_9) {
		tp_poll_idx = (uint8_t)((tp_poll_idx + 1u) % 4u);
		tp_apply_acfg();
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
