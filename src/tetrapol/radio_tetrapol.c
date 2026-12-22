// SPDX-License-Identifier: GPL-3.0-or-later
// TETRAPOL receive on the DM-32UV (ported from Retevis-C62-Ultra62).
#include "config.h"
#if CONFIG_TETRAPOL
#include <stddef.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "board.h"
#include "hal_time.h"
#include "hal_baseband.h"
#include "radio/radio_sm.h"
#include "tetrapol/radio_tetrapol.h"
#include "tetrapol/Tetrapol.h"

#define RING        2048u
#define BLOCK       128u
#define PCM_RING    2048u
#define TASK_STACK  512u
#define TASK_PRIO   4
#define HZ_START    390000000u

typedef struct {
    int16_t ring[RING];
    int16_t pcm[PCM_RING];
} tp_mem_t;

static tp_mem_t *volatile mem;
static volatile uint32_t head, tail;
static volatile uint32_t pcm_head, pcm_tail;
static volatile bool running;
static volatile bool req_on;
static volatile uint32_t cur_hz = HZ_START;
static TaskHandle_t tp_task;
static StaticTask_t tp_tcb;
static StackType_t tp_stack[TASK_STACK];

static void on_audio(const int16_t pcm[TETRAPOL_FRAME_SAMPLES])
{
    if (!mem)
        return;
    for (uint32_t i = 0; i < TETRAPOL_FRAME_SAMPLES; i++) {
        uint32_t next = (pcm_head + 1u) & (PCM_RING - 1u);
        if (next == pcm_tail)
            break;
        mem->pcm[pcm_head] = pcm[i];
        pcm_head = next;
    }
}

static void on_wide_rx(void *ctx, const int16_t *samples, size_t count)
{
    (void)ctx;
    if (!mem || !running)
        return;
    for (size_t i = 0; i < count; i++) {
        uint32_t next = (head + 1u) & (RING - 1u);
        if (next == tail)
            break;
        mem->ring[head] = samples[i];
        head = next;
    }
}

static void tetrapol_worker(void *arg)
{
    (void)arg;
    int16_t blk[BLOCK];
    while (running) {
        uint32_t avail = (head - tail) & (RING - 1u);
        if (avail >= BLOCK) {
            for (uint32_t i = 0; i < BLOCK; i++) {
                blk[i] = mem->ring[tail];
                tail = (tail + 1u) & (RING - 1u);
            }
            tetrapol_processSamples(blk, BLOCK, hal_time_ms());

            tetrapolFollowReq_t req;
            if (tetrapol_takeFollowReq(&req)) {
                if (req.returnHome) {
                    cur_hz = tetrapol_getHomeFreqHz();
                    tetrapol_retuneReset(cur_hz, -1, false);
                } else if (req.active && req.targetFreqHz != 0u) {
                    cur_hz = req.targetFreqHz;
                    tetrapol_retuneReset(cur_hz, req.hasScr ? (int)req.scr : -1, true);
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    vTaskDelete(NULL);
}

bool radio_tetrapol_begin(uint32_t hz)
{
    if (running)
        return true;
    mem = (tp_mem_t *)pvPortMalloc(sizeof(tp_mem_t));
    if (!mem)
        return false;
    memset(mem, 0, sizeof(tp_mem_t));
    head = tail = 0;
    pcm_head = pcm_tail = 0;
    cur_hz = hz ? hz : HZ_START;

    tetrapol_init();
    tetrapol_reset(cur_hz);
    tetrapol_setAudioCallback(on_audio);

    running = true;
    req_on = true;
    tp_task = xTaskCreateStatic(tetrapol_worker, "tetrapol", TASK_STACK, NULL, TASK_PRIO, tp_stack, &tp_tcb);
    if (board_baseband() && board_baseband()->rx_wide_start)
        board_baseband()->rx_wide_start(on_wide_rx, NULL);
    return true;
}

void radio_tetrapol_select(uint32_t hz)
{
    if (!hz)
        return;
    cur_hz = hz;
    if (running)
        tetrapol_reset(hz);
}

void radio_tetrapol_end(void)
{
    if (!running)
        return;
    running = false;
    req_on = false;
    if (board_baseband() && board_baseband()->rx_wide_stop)
        board_baseband()->rx_wide_stop();
    vTaskDelay(pdMS_TO_TICKS(20));
    if (mem) {
        vPortFree(mem);
        mem = NULL;
    }
}

bool radio_tetrapol_running(void) { return running; }
bool radio_tetrapol_streaming(void) { return running && pcm_head != pcm_tail; }
uint32_t radio_tetrapol_hz(void) { return cur_hz; }
bool radio_tetrapol_requested(void) { return req_on; }

void radio_tetrapol_set_follow(bool en) { tetrapol_setFollowEnabled(en); }
void radio_tetrapol_set_skip_enc(bool en) { tetrapol_setSkipEncrypted(en); }
void radio_tetrapol_set_band_plan(uint8_t plan) { tetrapol_setBandPlan(plan); }
void radio_tetrapol_get_status(tetrapolStatus_t *st)
{
    if (st)
        tetrapol_getStatus(st);
}
#endif // CONFIG_TETRAPOL
