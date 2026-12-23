// SPDX-License-Identifier: GPL-3.0-or-later
// TETRAPOL receive on the Baofeng DM-32UV (HR_C7000 32 kHz wide discriminator
// via C7_AUDIO_DIV/4 + FD6818 + integer-only PAS 0001-2 / RP-CELP decoder).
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
#include "radio/radio_sm.h"
#include "tetrapol/radio_tetrapol.h"
#include "tetrapol/Tetrapol.h"

#define WIDE_RING       2048u               /* 64 ms at 32 kHz (power of 2) */
#define BLOCK           128u                /* 4 ms at 32 kHz (32 bits) */
#define PCM_RING        2048u               /* 256 ms at 8 kHz (power of 2) */
#define PCM_PRIME       (3u * TETRAPOL_FRAME_SAMPLES) /* 60 ms prebuffer */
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
static volatile uint16_t wide_peak;
static volatile uint8_t  last_err;
static volatile bool running;
static volatile bool worker_done;
static volatile bool req_on;
static volatile bool streaming;
static volatile bool stream_want;
static bool primed, routed;
static volatile uint32_t cur_hz = HZ_START, home_hz = HZ_START;
static TaskHandle_t tp_task;
static SemaphoreHandle_t tp_lock;

static void retune_rf(uint32_t hz)
{
    if (hz == 0u || board.radio == NULL || board.radio->rx == NULL)
        return;
    subtone_t none = { 0 };
    (void)board.radio->rx(hz, RADIO_BW_12K5, &none);
}

static void on_audio(const int16_t pcm[TETRAPOL_FRAME_SAMPLES])
{
    tp_mem_t *m = mem;
    if (!m || !running)
        return;
    uint32_t h = pcm_head;
    if (PCM_RING - (h - pcm_tail) < TETRAPOL_FRAME_SAMPLES)
        return;
    for (uint32_t i = 0; i < TETRAPOL_FRAME_SAMPLES; i++) {
        m->pcm[(h + i) & (PCM_RING - 1u)] = pcm[i];
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    pcm_head = h + TETRAPOL_FRAME_SAMPLES;
    stream_want = true;
}

static void audio_block(const int16_t *mic, int16_t *spk, void *ctx)
{
    (void)mic;
    (void)ctx;
    tp_mem_t *m = mem;
    uint32_t t = pcm_tail, n = pcm_head - t;
    bool on = false;

    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (n >= PCM_PRIME)
        primed = true;
    if (primed && n < AUDIO_BLOCK_SAMPLES)
        primed = false;

    if (m != NULL && primed) {
        for (uint32_t i = 0; i < AUDIO_BLOCK_SAMPLES; i++) {
            spk[i] = m->pcm[(t + i) & (PCM_RING - 1u)];
        }
        pcm_tail = t + AUDIO_BLOCK_SAMPLES;
        on = true;
    } else {
        memset(spk, 0, AUDIO_BLOCK_SAMPLES * sizeof(int16_t));
    }

    if (on != routed) {
        routed = on;
        if (board.audio != NULL && board.audio->speaker_pcm != NULL)
            board.audio->speaker_pcm(on);
    }
}

static void on_wide_rx(const int16_t *samples, uint16_t count, bool gap, void *ctx)
{
    (void)gap;
    (void)ctx;
    tp_mem_t *m = mem;
    if (!m || !running)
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

static void tetrapol_worker(void *arg)
{
    (void)arg;
    int16_t blk[BLOCK];
    while (running) {
        if (stream_want && !streaming && board.audio != NULL && board.audio->start != NULL) {
            streaming = board.audio->start(audio_block, NULL);
        }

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

            tetrapolFollowReq_t req;
            if (tetrapol_takeFollowReq(&req)) {
                if (req.returnHome) {
                    cur_hz = home_hz;
                    retune_rf(cur_hz);
                    tetrapol_onReturnHome(cur_hz);
                } else if (req.active && req.targetFreqHz != 0u) {
                    cur_hz = req.targetFreqHz;
                    retune_rf(cur_hz);
                    tetrapol_retuneReset(cur_hz, req.hasScr ? (int)req.scr : -1, true);
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(4));
        }
    }
    worker_done = true;
    vTaskDelete(NULL);
}

bool radio_tetrapol_begin(uint32_t hz)
{
    if (running)
        return true;
    last_err = 0u;
    wide_samples = 0u;
    wide_peak = 0u;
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
    streaming = stream_want = false;
    worker_done = false;
    cur_hz = home_hz = hz ? hz : HZ_START;

    tetrapol_init();
    tetrapol_reset(cur_hz);
    tetrapol_setAudioCallback(on_audio);

    /* Critical: HR_C7000 air_take() ONLY succeeds in RADIO_MODE_DMR (digital mode)
     * with no FM receive copy (APRS) active! */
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
    if (!hz)
        return;
    cur_hz = home_hz = hz;
    if (running) {
        pcm_head = pcm_tail = 0;
        primed = false;
        retune_rf(hz);
        tetrapol_reset(hz);
    }
}

void radio_tetrapol_end(void)
{
    if (!running)
        return;
    req_on = false;
    if (streaming && board.audio != NULL) {
        if (board.audio->stop != NULL)
            board.audio->stop();
        if (board.audio->speaker_pcm != NULL)
            board.audio->speaker_pcm(false);
        streaming = false;
        routed = false;
        primed = false;
    }
    if (board.baseband != NULL && board.baseband->rx_stop != NULL)
        board.baseband->rx_stop();
    running = false;
    for (int i = 0; i < 50 && !worker_done; i++)
        vTaskDelay(pdMS_TO_TICKS(2));
    tp_task = NULL;
    if (mem) {
        tp_mem_t *m = mem;
        mem = NULL;
        vPortFree(m);
    }
}

bool radio_tetrapol_running(void) { return running; }
bool radio_tetrapol_streaming(void) { return running && streaming && primed; }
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
    d->wide_peak    = wide_peak;
    d->err          = last_err;
    d->running      = running;
}
#endif // CONFIG_TETRAPOL
