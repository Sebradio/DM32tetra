// SPDX-License-Identifier: GPL-3.0-or-later
// TETRAPOL receive on the Baofeng DM-32UV (HR_C7000 32 kHz wide discriminator
// via C7_AUDIO_DIV/4 + FD6818 + integer-only PAS 0001-2 / RP-CELP decoder).
// Audio output pushes 32-sample 8 kHz chunks directly to C7_PROMPT_FIFO with
// the 200 us settle interval: no IRQ_PCM_WR, no C7_AUDIO_PCM_MIC, no TIMER_PCM,
// and no 6 KB audio_task stack.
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

#define WIDE_RING       1024u               /* 32 ms at 32 kHz (power of 2) */
#define BLOCK           128u                /* 4 ms at 32 kHz (32 bits) */
#define PCM_RING        1024u               /* 128 ms at 8 kHz (power of 2) */
#define PCM_PRIME       (3u * TETRAPOL_FRAME_SAMPLES) /* 60 ms prebuffer */
#define PROMPT_CHUNK    32u                 /* C7_PROMPT_CHUNK (4 ms at 8 kHz) */
#define SETTLE_US       200u                /* HRC_PROMPT_SETTLE_US */
#define TASK_STACK      896u                /* 3584 B (stack-check verified) */
#define TASK_PRIO       4
#define HZ_START        390000000u

typedef struct {
    int16_t ring[WIDE_RING];
    int16_t pcm[PCM_RING];
} tp_mem_t;

static tp_mem_t *volatile mem;
static volatile uint32_t head, tail;
static volatile uint32_t pcm_head, pcm_tail;
static volatile uint32_t wide_samples;
static volatile uint32_t fifo_pushes;
static volatile uint16_t wide_peak;
static volatile uint16_t last_pcm_peak;
static volatile uint8_t  last_err;
static volatile bool running;
static volatile bool worker_done;
static volatile bool req_on;
static volatile bool audio_en;
static volatile bool pending_retune;
static volatile uint32_t pending_hz;
static bool primed, routed;
static bool fifo_settling;
static uint32_t fifo_ready_at;
static volatile uint32_t cur_hz = HZ_START, home_hz = HZ_START;
static TaskHandle_t tp_task;
static SemaphoreHandle_t tp_lock;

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
    if (!audio_en)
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

static void service_prompt_fifo(void)
{
    tp_mem_t *m = mem;
    if (!audio_en || pending_retune || !m) {
        if (routed)
            spk_route(false);
        primed = false;
        fifo_settling = false;
        pcm_head = pcm_tail = 0;
        return;
    }

    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint32_t t = pcm_tail;
    uint32_t n = pcm_head - t;

    if (!primed) {
        if (n >= PCM_PRIME) {
            primed = true;
            fifo_settling = false;
            spk_route(true);
        } else {
            return;
        }
    }

    if (n < PROMPT_CHUNK) {
        primed = false;
        fifo_settling = false;
        spk_route(false);
        return;
    }

    if (!fifo_settling) {
        if (hrc_audio_prompt_room()) {
            fifo_ready_at = hal_micros() + SETTLE_US;
            fifo_settling = true;
        }
        return;
    }

    if ((int32_t)(hal_micros() - fifo_ready_at) < 0)
        return;

    fifo_settling = false;
    int16_t chunk[PROMPT_CHUNK];
    for (uint32_t i = 0; i < PROMPT_CHUNK; i++) {
        chunk[i] = m->pcm[(t + i) & (PCM_RING - 1u)];
    }
    if (hrc_audio_prompt_push32(chunk)) {
        pcm_tail = t + PROMPT_CHUNK;
        fifo_pushes++;
    }
}

static void on_wide_rx(const int16_t *samples, uint16_t count, bool gap, void *ctx)
{
    (void)gap;
    (void)ctx;
    tp_mem_t *m = mem;
    if (!m || !running || pending_retune)
        return;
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
        }
    }
    wide_peak = pk;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    head = h;
}

static void do_worker_retune(uint32_t hz, int forced_scr, bool is_follow)
{
    head = tail = 0;
    pcm_head = pcm_tail = 0;
    primed = false;
    fifo_settling = false;
    spk_route(false);
    wide_samples = 0u;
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

        service_prompt_fifo();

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

            service_prompt_fifo();

            tetrapolFollowReq_t req;
            if (!pending_retune && tetrapol_takeFollowReq(&req)) {
                if (req.returnHome) {
                    do_worker_retune(home_hz, -1, false);
                } else if (req.active && req.targetFreqHz != 0u) {
                    do_worker_retune(req.targetFreqHz, req.hasScr ? (int)req.scr : -1, true);
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS((audio_en && primed) ? 1 : 3));
        }
    }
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
    wide_peak = 0u;
    last_pcm_peak = 0u;
    audio_en = false;       /* Press 3 to enable direct C7_PROMPT_FIFO audio */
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
    primed = routed = false;
    fifo_settling = false;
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

void radio_tetrapol_end(void)
{
    if (!running)
        return;
    req_on = false;
    pending_retune = false;
    audio_en = false;
    if (board.baseband != NULL && board.baseband->rx_stop != NULL)
        board.baseband->rx_stop();
    running = false;
    for (int i = 0; i < 50 && !worker_done; i++)
        vTaskDelay(pdMS_TO_TICKS(2));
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
    d->wide_peak    = wide_peak;
    d->pcm_peak     = last_pcm_peak;
    d->err          = last_err;
    d->running      = running;
    d->audio_en     = audio_en;
}
#endif // CONFIG_TETRAPOL
