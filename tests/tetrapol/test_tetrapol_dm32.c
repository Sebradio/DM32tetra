#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "tetrapol_dm32.h"

static int g_audio_frames = 0;
static void on_audio(const int16_t pcm[TETRAPOL_FRAME_SAMPLES])
{
    (void)pcm;
    g_audio_frames++;
}

int main(void)
{
    tetrapol_init();
    tetrapol_setAudioCallback(on_audio);
    tetrapol_reset(390000000u);

    /* 1. Verify band plan conversions */
    uint32_t f_inpt = tetrapol_channelToFreq(2136u, TETRAPOL_PLAN_INPT_10K);
    uint16_t ch_back = tetrapol_freqToChannel(f_inpt, TETRAPOL_PLAN_INPT_10K);
    printf("INPT ch 2136 -> %u Hz -> ch %u\n", (unsigned)f_inpt, (unsigned)ch_back);
    if (ch_back != 2136u)
        return 1;

    /* 2. Verify RFSI lookup (ANTARES / INPT) */
    tetrapolRfsiInfo_t info;
    if (!tetrapol_decodeRfsi("340-2-20-014", &info))
        return 2;
    printf("RFSI 340-2-20-014 -> dept='%s', fleet='%s', vehicle='%s', unit='%s'\n",
           info.dept, info.fleet, info.vehicle, info.unit);

    /* 3. Exercise integer 48 kHz GMSK demodulator with synthetic alternating square wave */
    int16_t samples[480]; /* 10 ms @ 48 kHz = 80 bits @ 8 kbps */
    for (int i = 0; i < 480; i++) {
        samples[i] = ((i / 6) & 1) ? 12000 : -12000;
    }
    for (uint32_t t = 0; t < 200; t += 10) {
        tetrapol_processSamples(samples, 480, t);
    }

    /* 4. Exercise direct raw-bit entry point (future bypass if hardware exposes raw bits) */
    uint8_t raw[160];
    for (int i = 0; i < 160; i++)
        raw[i] = (uint8_t)(i & 1);
    tetrapol_feedRawBits(raw, 160, 210);

    tetrapolStatus_t st;
    tetrapol_getStatus(&st);
    printf("Status ok: home=%u Hz, active=%u Hz, scr=%d, bandPlan=%u, audioFrames=%d\n",
           (unsigned)st.homeFreqHz, (unsigned)st.activeFreqHz,
           (int)st.scr, (unsigned)st.bandPlan, g_audio_frames);
    return 0;
}
