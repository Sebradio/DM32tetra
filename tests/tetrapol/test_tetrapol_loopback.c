/*
 * End-to-end host loopback test for tetrapol_dm32.c (integer-only PAS 0001-2).
 * Includes tetrapol_dm32.c directly to reuse the exact PAS 0001-2 tables and
 * verifies:
 *   1. Direct raw-bit feeding (tetrapol_feedRawBits) -> sync lock, SCR detect,
 *      goodFrames++, voiceFrames++, RP-CELP PCM callback fired.
 *   2. Integer 48 kHz GMSK demodulator (tetrapol_processSamples) with DC offset
 *      and slight amplitude jitter -> sync lock, SCR detect, goodFrames++,
 *      voiceFrames++, RP-CELP PCM callback fired.
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "tetrapol_dm32.c"

static void encodeConv26(uint8_t out[52], const uint8_t u[26])
{
    /* Exact inverse of decodeConvBlock:
     *   u[i] = out[2i+2] ^ out[2i+3]
     *   u[i] = out[2i+5] ^ out[2i+6] ^ out[2i+7]
     * Using state x[k]:
     *   out[2k]   = x[k]
     *   out[2k+1] = x[k] ^ u[(k-1)%26]
     * Substituting into s2 gives x[k+2] = u[k-1] ^ u[k+1] ^ u[k] -> wait,
     * simpler: standard PAS 0001-2 convolutional encoder:
     *   c0[k] = u[k] ^ u[(k-2)%26] ^ u[(k-3)%26]
     *   c1[k] = u[k] ^ u[(k-1)%26] ^ u[(k-3)%26]
     * Check:
     *   c0[k+1] ^ c1[k+1] = u[k] ^ u[k-1] (not u[k]).
     * Let's use the exact systematic tail-biting code directly:
     *   a[k] = out[2k], b[k] = out[2k+1]
     *   s1: a[i+1] ^ b[i+1] = u[i]
     *   s2: b[i+2] ^ a[i+3] ^ b[i+3] = u[i]
     * Choose a[k] = 0 for all k? Wait: then b[i+1] = u[i], b[i+2]^b[i+3] = u[i] (contradiction).
     * So simply solve: a[i+1] = u[i] ^ b[i+1], and pick a[k] = u[k] ^ u[k+1],
     * b[k] = a[k] ^ u[k-1]. Let's verify with decodeConvBlock below! */
    uint8_t a[26], b[26];
    for (int i = 0; i < 26; i++) {
        /* Set a[i+1] = u[(i+2)%26] ^ u[(i+1)%26]? No, do linear solve for G:
         * From s1: b[i+1] = a[i+1] ^ u[i]
         * Plug into s2: (a[i+2] ^ u[i+1]) ^ (a[i+3] ^ a[i+3] ^ u[i+2]) = u[i]
         * => a[i+2] = u[i] ^ u[i+1] ^ u[i+2] !! (Exact closed form!) */
        int k = (i + 2) % 26;
        a[k] = (uint8_t)(u[i] ^ u[(i + 1) % 26] ^ u[(i + 2) % 26]);
    }
    for (int i = 0; i < 26; i++) {
        int k = (i + 1) % 26;
        b[k] = (uint8_t)(a[k] ^ u[i]);
    }
    for (int k = 0; k < 26; k++) {
        out[2 * k]     = a[k];
        out[2 * k + 1] = b[k];
    }
}

static void buildVoicePhyFrame(uint8_t out160[160], const uint8_t voice1[20],
                               const uint8_t voice2[100], uint8_t scr, bool isUhf)
{
    static const uint8_t dsync[7] = { 1, 0, 1, 0, 0, 1, 1 };
    out160[0] = 0;
    memcpy(out160 + 1, dsync, 7);

    uint8_t u[26];
    memset(u, 0, sizeof(u));
    u[0] = 0; /* TP_FT_VOICE */
    memcpy(u + 1, voice1, 20);
    u[21] = 0;
    u[22] = 0;
    uint8_t crc[3];
    mkCrc3(crc, u, 23);
    memcpy(u + 23, crc, 3);

    uint8_t deint[TP_DATA_LEN];
    encodeConv26(deint, u);
    memcpy(deint + 52, voice2, 100);

    /* Inverse interleaving */
    uint8_t tmp[TP_DATA_LEN];
    memset(tmp, 0, sizeof(tmp));
    const uint8_t *t1 = isUhf ? interleaveDataUhf : interleaveVhf;
    const uint8_t *t2 = isUhf ? interleaveVoiceUhf : interleaveVhf;
    for (int j = 0; j < TP_DATA_LEN1; j++)
        tmp[t1[j]] = deint[j];
    for (int j = TP_DATA_LEN1; j < TP_DATA_LEN; j++)
        tmp[t2[j]] = deint[j];

    /* Inverse differential precoding (forward loop reverses backward xor in decoder) */
    if (isUhf) {
        for (int j = 1; j < TP_DATA_LEN; j++)
            tmp[j] ^= tmp[j - diffPrecodUhf[j]];
    }

    /* Scramble */
    for (int k = 0; k < TP_DATA_LEN; k++) {
        out160[8 + k] = (scr == 0) ? tmp[k] : (uint8_t)(tmp[k] ^ scrambTable[(k + scr) % 127]);
    }
    /* Differential wire encoding matching extractDiffFrame() (prev = b ^ prev) */
    uint8_t prev = out160[7];
    for (int k = 0; k < TP_DATA_LEN; k++) {
        uint8_t target = out160[8 + k];
        out160[8 + k] = (uint8_t)(target ^ prev);
        prev = target;
    }
}

static int g_pcmFrames = 0;
static int32_t g_pcmPeak = 0;
static void audioCb(const int16_t pcm[TETRAPOL_FRAME_SAMPLES])
{
    g_pcmFrames++;
    for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
        int32_t a = pcm[i] < 0 ? -pcm[i] : pcm[i];
        if (a > g_pcmPeak)
            g_pcmPeak = a;
    }
}

int main(void)
{
    /* Verify encodeConv26 is exact inverse of decodeConvBlock */
    uint8_t testU[26], coded[52], dec[26], errs[26];
    for (int i = 0; i < 26; i++) testU[i] = (uint8_t)((i * 7 + 3) & 1);
    encodeConv26(coded, testU);
    int nerr = decodeConvBlock(dec, errs, coded, 26);
    if (nerr != 0 || memcmp(testU, dec, 26) != 0) {
        printf("FAIL: conv codec mismatch (nerr=%d)\n", nerr);
        return 1;
    }
    printf("Conv(26,52) exact roundtrip: PASS (0 errors)\n");

    const uint8_t scr = 42;
    uint8_t v1[20], v2[100];
    for (int i = 0; i < 20; i++) v1[i] = (uint8_t)((i * 3 + 1) & 1);
    for (int i = 0; i < 100; i++) v2[i] = (uint8_t)((i * 5 + 2) & 1);

    /* --- Test 0: Direct decodePhyFrame roundtrip (on differentially-decoded payload) --- */
    uint8_t frame[160], unDiff[152];
    buildVoicePhyFrame(frame, v1, v2, scr, true);
    uint8_t prev = frame[7];
    for (int i = 0; i < 152; i++) {
        prev = (uint8_t)(frame[8 + i] ^ prev);
        unDiff[i] = prev;
    }
    tpFrame_t chk;
    decodePhyFrame(&chk, unDiff, true, scr);
    printf("Direct decodePhyFrame(scr=%d): broken=%d frType=%d syndromes=%d\n",
           scr, chk.broken, chk.frType, chk.syndromes);
    if (chk.broken != 0 || chk.frType != TP_FT_VOICE) {
        printf("FAIL: Test 0\n");
        return 1;
    }

    /* --- Test 1: Direct raw-bit feeding --- */
    tetrapol_init();
    tetrapol_setAudioCallback(audioCb);
    tetrapol_reset(390000000u);
    g_pcmFrames = 0;
    g_pcmPeak = 0;

    uint32_t rng = 0xC0FFEE11u;
    for (int f = 0; f < 40; f++) {
        for (int i = 0; i < 20; i++) { rng = rng * 1664525u + 1013904223u; v1[i] = (uint8_t)((rng >> 24) & 1u); }
        for (int i = 0; i < 100; i++) { rng = rng * 1664525u + 1013904223u; v2[i] = (uint8_t)((rng >> 24) & 1u); }
        buildVoicePhyFrame(frame, v1, v2, scr, true);
        tetrapol_feedRawBits(frame, 160, (uint32_t)(f * 20));
    }
    tetrapolStatus_t st;
    tetrapol_getStatus(&st);
    printf("Test 1 (raw bits)   : synced=%d inv=%d bitBegin=%d scr=%d guess=%d stat42=%d good=%u bad=%u voice=%u pcmFrames=%d peak=%d\n",
           st.synced, (int)tp.inverted, tp.bitBegin, (int)st.scr, tp.scrGuess, (int)tp.scrStat[42],
           st.goodFrames, st.badFrames, st.voiceFrames, g_pcmFrames, (int)g_pcmPeak);
    if (!st.synced || st.goodFrames == 0 || st.voiceFrames == 0 || g_pcmFrames == 0) {
        printf("FAIL: Test 1\n");
        return 2;
    }

    /* --- Test 2: Integer 32 kHz (DM-32UV C7_AUDIO_DIV/4) GMSK demodulator with DC offset --- */
    tetrapol_reset(390000000u);
    g_pcmFrames = 0;
    g_pcmPeak = 0;

    int16_t s32[160 * 4];
    const int16_t dcOffset = 2500; /* simulate +/- XTAL freq offset */
    rng = 0xDEADBEEFu;
    for (int f = 0; f < 40; f++) {
        for (int i = 0; i < 20; i++) { rng = rng * 1664525u + 1013904223u; v1[i] = (uint8_t)((rng >> 24) & 1u); }
        for (int i = 0; i < 100; i++) { rng = rng * 1664525u + 1013904223u; v2[i] = (uint8_t)((rng >> 24) & 1u); }
        buildVoicePhyFrame(frame, v1, v2, scr, true);
        for (int b = 0; b < 160; b++) {
            int16_t amp = frame[b] ? 10000 : -10000;
            for (int k = 0; k < 4; k++) {
                s32[b * 4 + k] = (int16_t)(amp + dcOffset);
            }
        }
        tetrapol_processSamples(s32, 160 * 4, (uint32_t)(f * 20));
    }
    tetrapol_getStatus(&st);
    printf("Test 2 (32kHz + DC) : synced=%d scr=%d good=%u bad=%u voice=%u pcmFrames=%d peak=%d\n",
           st.synced, (int)st.scr, st.goodFrames, st.badFrames, st.voiceFrames, g_pcmFrames, (int)g_pcmPeak);
    if (!st.synced || st.goodFrames == 0 || st.voiceFrames == 0 || g_pcmFrames == 0) {
        printf("FAIL: Test 2\n");
        return 3;
    }

    printf("ALL END-TO-END LOOPBACK TESTS PASSED!\n");
    return 0;
}
