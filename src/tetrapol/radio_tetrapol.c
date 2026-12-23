// SPDX-License-Identifier: GPL-3.0-or-later
// TETRAPOL receive on the Baofeng DM-32UV (HR_C7000 32 kHz wide discriminator
// via C7_AUDIO_DIV/4 + FD6818 + integer-only PAS 0001-2 / RP-CELP decoder).
//
// Live-tunable direct C7_PROMPT_FIFO audio feeder driven by TIMER_PCM (IRQ_TIMER6):
// keys 4..9 adjust upsample ratio, interp/440Hz tone test, settle_us, gain,
// byte order/polarity, and poll_us in real time without reflashing.
#include "config.h"
#if CONFIG_TETRAPOL
#include <stddef.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "board.h"
#include "hal_audio.h"
#include "hal_radio.h"
#include "hal_time.h"
#include "hal_baseband.h"
#include "audio_pcm.h"
#include "radio/radio_sm.h"
#include "tetrapol/radio_tetrapol.h"
#include "tetrapol/Tetrapol.h"

#define WIDE_RING       2048u               /* 64 ms at 32 kHz (power of 2) */
#define BLOCK           128u                /* 4 ms at 32 kHz (32 bits) */
#define PCM_RING        1024u               /* 128 ms at 8 kHz (power of 2) */
#define PCM_PRIME       (4u * TETRAPOL_FRAME_SAMPLES) /* 80 ms prebuffer */
#define PROMPT_CHUNK    32u                 /* C7_PROMPT_CHUNK */
#define IDLE_POLL_US    2000u               /* poll interval while waiting */
#define HANG_CHUNKS     200u                /* ~200 ms silence hang time */
#define TASK_STACK      896u                /* 3584 B (stack-check verified) */
#define TASK_PRIO       4
#define HZ_START        390000000u

/* 18-sample ~444 Hz sine wave at 8 kHz (peak ~12000) for clean hardware FIFO test */
static const int16_t kTone8k[18] = {
        0,  4104,  7713, 10392, 11818, 11818, 10392,  7713,  4104,
        0, -4104, -7713,-10392,-11818,-11818,-10392, -7713, -4104
};

typedef struct {
    int16_t ring[WIDE_RING];
    int16_t pcm[PCM_RING];
} tp_mem_t;

static tp_mem_t *volatile mem;
static volatile uint32_t head, tail;
static volatile uint32_t pcm_head, pcm_tail;
static volatile uint32_t wide_samples;
static volatile uint32_t fifo_pushes;
static volatile uint32_t wide_drops;
static volatile uint32_t hw_gaps;
static volatile uint16_t wide_peak;
static volatile uint16_t last_pcm_peak;
static volatile uint8_t  last_err;
static volatile bool running;
static volatile bool worker_done;
static volatile bool req_on;
static volatile bool audio_en;
static volatile bool pending_retune;
static volatile uint32_t pending_hz;
static volatile bool primed;
static volatile bool spk_off_req;
static bool routed;
static bool timer_on;
static bool fifo_settling;
static uint32_t fifo_ready_at;
static uint16_t hang_left;
static int32_t upsamp_prev;
static uint32_t upsamp_phase;   /* Q8 fractional phase for 1x/2x/3x/4x */
static uint8_t tone_idx;
static volatile uint32_t cur_hz = HZ_START, home_hz = HZ_START;
static TaskHandle_t tp_task;
static SemaphoreHandle_t tp_lock;

static volatile radio_tetrapol_audio_cfg_t acfg = {
    .upsamp    = 4u,
    .mode      = 0u,
    .settle_us = 200u,
    .poll_us   = 200u,
    .gain_idx  = 1u,
    .byte_mode = 0u,
};

static void tp_mutex_lock(void)
{
    if (tp_lock != NULL)
        xSemaphoreTake(tp_lock, portMAX_DELAY);
}

static void tp_mutex_unlock(void)
{
    if (tp_lock != NULL)
        xSemaphoreGive(tp_lock);
}

static void spk_route(bool on)
{
    if (on != routed) {
        routed = on;
        if (board.audio != NULL && board.audio->speaker_pcm != NULL)
            board.audio->speaker_pcm(on);
    }
}

static inline int16_t apply_gain_fmt(int32_t v, uint8_t gain_idx, uint8_t byte_mode)
{
    if (gain_idx == 0u)      v >>= 1;
    else if (gain_idx == 2u) v <<= 1;
    else if (gain_idx == 3u) v <<= 2;
    if (v > 32767)  v = 32767;
    if (v < -32768) v = -32768;
    if (byte_mode == 2u) {
        v = -v;
        if (v > 32767) v = 32767;
    }
    int16_t s = (int16_t)v;
    if (byte_mode == 1u) {
        uint16_t u = (uint16_t)s;
        s = (int16_t)((u >> 8) | (u << 8));
    }
    return s;
}

static int16_t next_in_sample(tp_mem_t *m, uint32_t *t, uint32_t *avail, bool tone_mode)
{
    if (tone_mode) {
        int16_t s = kTone8k[tone_idx];
        tone_idx = (uint8_t)((tone_idx + 1u) % 18u);
        return s;
    }
    if (*avail > 0u) {
        int16_t s = m->pcm[(*t) & (PCM_RING - 1u)];
        (*t)++;
        (*avail)--;
        return s;
    }
    return 0;
}

/* Runs in IRQ_TIMER6 (TIMER_PCM) context */
static uint32_t tp_fifo_tick(void)
{
    tp_mem_t *m = mem;
    radio_tetrapol_audio_cfg_t cfg = acfg;
    bool tone_mode = (cfg.mode == 2u);
    uint32_t poll_us = cfg.poll_us ? cfg.poll_us : 200u;
    uint32_t settle_us = cfg.settle_us ? cfg.settle_us : 200u;

    if (!running || !audio_en || pending_retune || !m || (!primed && !tone_mode)) {
        fifo_settling = false;
        return IDLE_POLL_US;
    }

    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint32_t t = pcm_tail;
    uint32_t n = pcm_head - t;

    if (!tone_mode && n < 32u && hang_left == 0u) {
        primed = false;
        fifo_settling = false;
        spk_off_req = true;
        upsamp_prev = 0;
        upsamp_phase = 0u;
        return IDLE_POLL_US;
    }

    if (!fifo_settling) {
        if (!hrc_audio_prompt_room())
            return poll_us;
        fifo_ready_at = hal_micros() + settle_us;
        fifo_settling = true;
        return settle_us;
    }

    int32_t wait = (int32_t)(fifo_ready_at - hal_micros());
    if (wait > 0)
        return (uint32_t)wait;

    fifo_settling = false;
    if (!hrc_audio_prompt_room())
        return poll_us;

    /* Exact step in Q8: step = 256 / upsamp (256, 128, 85, 64) */
    uint32_t up = cfg.upsamp;
    if (up < 1u || up > 4u) up = 4u;
    uint32_t step_q8 = (up == 3u) ? 85u : (256u / up);
    bool zoh = (cfg.mode == 1u);

    int16_t out[PROMPT_CHUNK];
    if (tone_mode || n >= 32u) {
        int32_t prev = upsamp_prev;
        int32_t cur = prev;
        uint32_t ph = upsamp_phase;
        if (ph == 0u)
            cur = next_in_sample(m, &t, &n, tone_mode);
        for (uint32_t i = 0; i < PROMPT_CHUNK; i++) {
            int32_t v;
            if (zoh) {
                v = cur;
            } else {
                v = prev + (((cur - prev) * (int32_t)ph) >> 8);
            }
            out[i] = apply_gain_fmt(v, cfg.gain_idx, cfg.byte_mode);
            ph += step_q8;
            if (ph >= 256u) {
                ph -= 256u;
                prev = cur;
                cur = next_in_sample(m, &t, &n, tone_mode);
            }
        }
        if (hrc_audio_prompt_push32(out)) {
            upsamp_prev = cur;
            upsamp_phase = ph;
            if (!tone_mode) {
                pcm_tail = t;
                hang_left = HANG_CHUNKS;
            }
            fifo_pushes++;
        }
    } else {
        int32_t prev = upsamp_prev;
        for (uint32_t i = 0; i < PROMPT_CHUNK; i++) {
            prev = (prev * 7) >> 3;
            out[i] = apply_gain_fmt(prev, 1u, cfg.byte_mode);
        }
        if (hrc_audio_prompt_push32(out)) {
            upsamp_prev = prev;
            hang_left--;
        }
    }
    return poll_us;
}

static void start_prompt_timer(void)
{
    if (!timer_on) {
        timer_on = true;
        fifo_settling = false;
        hrc_audio_prompt_timer_start(tp_fifo_tick, IDLE_POLL_US);
    }
}

static void stop_prompt_timer(void)
{
    if (timer_on) {
        timer_on = false;
        hrc_audio_prompt_timer_stop();
        fifo_settling = false;
    }
}

static void retune_rf(uint32_t hz)
{
    if (hz == 0u || board.radio == NULL || board.radio->rx == NULL)
        return;
    subtone_t none = { 0 };
    tp_mutex_lock();
    (void)board.radio->rx(hz, RADIO_BW_12K5, &none);
    tp_mutex_unlock();
}

static void on_audio(const int16_t pcm[TETRAPOL_FRAME_SAMPLES])
{
    tp_mem_t *m = mem;
    if (!m || !running || pending_retune)
        return;
    uint16_t pk = 0u;
    for (uint32_t i = 0; i < TETRAPOL_FRAME_SAMPLES; i++) {
        int32_t s = pcm[i];
        uint16_t a = (uint16_t)(s < 0 ? -s : s);
        if (a > pk)
            pk = a;
    }
    last_pcm_peak = pk;
    if (!audio_en || acfg.mode == 2u)
        return;
    uint32_t h = pcm_head;
    if (PCM_RING - (h - pcm_tail) < TETRAPOL_FRAME_SAMPLES)
        return;
    for (uint32_t i = 0; i < TETRAPOL_FRAME_SAMPLES; i++) {
        m->pcm[(h + i) & (PCM_RING - 1u)] = pcm[i];
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    pcm_head = h + TETRAPOL_FRAME_SAMPLES;
}

static void service_audio_route(void)
{
    if (!audio_en || pending_retune) {
        if (timer_on)
            stop_prompt_timer();
        primed = false;
        spk_off_req = false;
        hang_left = 0u;
        upsamp_prev = 0;
        upsamp_phase = 0u;
        pcm_head = pcm_tail = 0;
        if (routed)
            spk_route(false);
        return;
    }

    if (!timer_on)
        start_prompt_timer();

    if (acfg.mode == 2u) {
        /* 440 Hz test tone mode: keep speaker routed continuously */
        if (!routed)
            spk_route(true);
        primed = true;
        return;
    }

    if (spk_off_req) {
        spk_off_req = false;
        if (routed)
            spk_route(false);
    }

    if (!primed) {
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if ((pcm_head - pcm_tail) >= PCM_PRIME) {
            upsamp_prev = 0;
            upsamp_phase = 0u;
            hang_left = HANG_CHUNKS;
            spk_route(true);
            __atomic_thread_fence(__ATOMIC_RELEASE);
            primed = true;
        }
    }
}

static void on_wide_rx(const int16_t *samples, uint16_t count, bool gap, void *ctx)
{
    (void)ctx;
    tp_mem_t *m = mem;
    if (!m || !running || pending_retune)
        return;
    if (gap)
        hw_gaps++;
    wide_samples += count;
    uint16_t pk = 0u;
    uint32_t h = head;
    for (uint16_t i = 0; i < count; i++) {
        int32_t s = samples[i];
        uint16_t a = (uint16_t)(s < 0 ? -s : s);
        if (a > pk)
            pk = a;
        if ((h - tail) < WIDE_RING) {
            m->ring[h & (WIDE_RING - 1u)] = samples[i];
            h++;
        } else {
            wide_drops++;
        }
    }
    wide_peak = pk;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    head = h;
}

static void do_worker_retune(uint32_t hz, int forced_scr, bool is_follow)
{
    primed = false;
    spk_off_req = false;
    hang_left = 0u;
    upsamp_prev = 0;
    upsamp_phase = 0u;
    fifo_settling = false;
    head = tail = 0;
    pcm_head = pcm_tail = 0;
    if (acfg.mode != 2u)
        spk_route(false);
    wide_samples = 0u;
    wide_drops = 0u;
    hw_gaps = 0u;
    wide_peak = 0u;
    last_pcm_peak = 0u;

    cur_hz = hz;
    retune_rf(hz);

    if (is_follow) {
        tetrapol_retuneReset(hz, forced_scr, true);
    } else {
        tetrapol_reset(hz);
    }
}

static void tetrapol_worker(void *arg)
{
    (void)arg;
    int16_t blk[BLOCK];
    while (running) {
        if (pending_retune) {
            uint32_t hz = pending_hz;
            home_hz = hz;
            do_worker_retune(hz, -1, false);
            pending_retune = false;
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        service_audio_route();

        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t avail = head - tail;
        if (avail >= BLOCK) {
            tp_mem_t *m = mem;
            if (!m)
                break;
            for (uint32_t i = 0; i < BLOCK; i++) {
                blk[i] = m->ring[(tail + i) & (WIDE_RING - 1u)];
            }
            tail += BLOCK;

            tetrapol_processSamples(blk, BLOCK, (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));

            service_audio_route();

            tetrapolFollowReq_t req;
            if (!pending_retune && tetrapol_takeFollowReq(&req)) {
                if (req.returnHome) {
                    do_worker_retune(home_hz, -1, false);
                } else if (req.active && req.targetFreqHz != 0u) {
                    do_worker_retune(req.targetFreqHz, req.hasScr ? (int)req.scr : -1, true);
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    stop_prompt_timer();
    spk_route(false);
    worker_done = true;
    vTaskDelete(NULL);
}

bool radio_tetrapol_begin(uint32_t hz)
{
    if (running)
        return true;
    last_err = 0u;
    wide_samples = 0u;
    fifo_pushes = 0u;
    wide_drops = 0u;
    hw_gaps = 0u;
    wide_peak = 0u;
    last_pcm_peak = 0u;
    audio_en = false;
    pending_retune = false;
    pending_hz = 0u;
    if (board.baseband == NULL || board.baseband->rx_wide_start == NULL) {
        last_err = 1u;
        return false;
    }
    if (tp_lock == NULL)
        tp_lock = xSemaphoreCreateMutex();
    tp_mem_t *m = (tp_mem_t *)pvPortMalloc(sizeof(tp_mem_t));
    if (!m) {
        last_err = 2u;
        return false;
    }
    memset(m, 0, sizeof(tp_mem_t));
    head = tail = 0;
    pcm_head = pcm_tail = 0;
    primed = routed = spk_off_req = timer_on = false;
    fifo_settling = false;
    hang_left = 0u;
    upsamp_prev = 0;
    upsamp_phase = 0u;
    tone_idx = 0u;
    worker_done = false;
    cur_hz = home_hz = hz ? hz : HZ_START;

    tetrapol_init();
    tetrapol_reset(cur_hz);
    tetrapol_setAudioCallback(on_audio);

    if (board.radio != NULL && board.radio->set_mode != NULL) {
        board.radio->set_mode(RADIO_MODE_DMR);
    }
    retune_rf(cur_hz);

    mem = m;
    running = true;
    req_on = true;
    if (xTaskCreate(tetrapol_worker, "tetrapol", TASK_STACK, NULL, TASK_PRIO, &tp_task) != pdPASS) {
        running = false;
        req_on = false;
        mem = NULL;
        vPortFree(m);
        last_err = 4u;
        return false;
    }
    if (!board.baseband->rx_wide_start(on_wide_rx, NULL)) {
        last_err = 3u;
        radio_tetrapol_end();
        return false;
    }
    return true;
}

void radio_tetrapol_select(uint32_t hz)
{
    if (hz < 100000000u || hz > 1000000000u)
        return;
    pending_hz = hz;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    pending_retune = true;
}

void radio_tetrapol_set_audio(bool en)
{
    audio_en = en;
}

void radio_tetrapol_set_audio_cfg(const radio_tetrapol_audio_cfg_t *cfg)
{
    if (!cfg)
        return;
    acfg = *cfg;
    upsamp_phase = 0u;
    fifo_settling = false;
}

void radio_tetrapol_end(void)
{
    if (!running)
        return;
    req_on = false;
    pending_retune = false;
    audio_en = false;
    stop_prompt_timer();
    if (board.baseband != NULL && board.baseband->rx_stop != NULL)
        board.baseband->rx_stop();
    running = false;
    for (int i = 0; i < 50 && !worker_done; i++)
        vTaskDelay(pdMS_TO_TICKS(2));
    stop_prompt_timer();
    spk_route(false);
    tp_task = NULL;
    if (mem) {
        tp_mem_t *m = mem;
        mem = NULL;
        vPortFree(m);
    }
}

bool radio_tetrapol_running(void) { return running; }
bool radio_tetrapol_streaming(void) { return running && audio_en && primed; }
uint32_t radio_tetrapol_hz(void) { return cur_hz; }
bool radio_tetrapol_requested(void) { return req_on; }

void radio_tetrapol_set_follow(bool en) { tetrapol_setFollow(en); }
void radio_tetrapol_set_skip_enc(bool en) { tetrapol_setSkipEnc(en); }
void radio_tetrapol_set_band_plan(uint8_t plan) { tetrapol_setBandPlan(plan); }
void radio_tetrapol_get_status(tetrapolStatus_t *st)
{
    if (st)
        tetrapol_getStatus(st);
}
void radio_tetrapol_get_diag(radio_tetrapol_diag_t *d)
{
    if (!d)
        return;
    d->wide_samples = wide_samples;
    d->fifo_pushes  = fifo_pushes;
    d->wide_drops   = wide_drops;
    d->hw_gaps      = hw_gaps;
    d->wide_peak    = wide_peak;
    d->pcm_peak     = last_pcm_peak;
    d->err          = last_err;
    d->running      = running;
    d->audio_en     = audio_en;
}
#endif // CONFIG_TETRAPOL
