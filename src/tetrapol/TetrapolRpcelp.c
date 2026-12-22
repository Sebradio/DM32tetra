/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Native C (float, zero-malloc) TETRAPOL 6 kbps RP-CELP speech decoder,
 * adapted from the GPL open-source rp-celp project (TenGbps/rp-celp,
 * Parnoud/tetrapol-rpcelp).
 *
 * Input : 120 unpacked voice bits (voice1[0..19] followed by voice2[0..99])
 * Output: 160 signed 16-bit PCM samples at 8000 Hz (20 ms frame)
 */

#include "Tetrapol.h"

#ifdef CONFIG_TETRAPOL

#include <math.h>
#include <string.h>

static const float QBL[8] = {
    0.30f, 0.45f, 0.60f, 0.74f, 0.86f, 0.98f, 1.14f, 1.23f
};

static const float stoGain[32] = {
    0.0f,    5.0f,    11.0f,   19.0f,   27.0f,   35.0f,   43.0f,   51.0f,
    59.0f,   71.0f,   87.0f,   103.0f,  119.0f,  143.0f,  175.0f,  207.0f,
    239.0f,  287.0f,  351.0f,  415.0f,  479.0f,  575.0f,  703.0f,  831.0f,
    959.0f,  1151.0f, 1407.0f, 1663.0f, 1919.0f, 2303.0f, 2815.0f, 3583.0f
};

static const float larRange[10][2] = {
    { -1.6250000f, 0.38465041f },
    { -0.7255134f, 1.62500000f },
    { -1.3538182f, 0.62888535f },
    { -0.4090979f, 1.36354402f },
    { -0.7099015f, 0.57737373f },
    { -0.4737691f, 0.82117651f },
    { -0.8141674f, 0.47146487f },
    { -0.5001262f, 0.71935197f },
    { -0.7204825f, 0.47273149f },
    { -0.3206912f, 0.55081164f }
};

/* Precomputed 1 / (1.001 * 1.05^i) for i = 1..10 (stability damping) */
static const float larDamp[10] = {
    0.9514290f, 0.9061229f, 0.8629742f, 0.8218802f, 0.7827430f,
    0.7454695f, 0.7099710f, 0.6761628f, 0.6439646f, 0.6132996f
};

/* Fractional delay interpolation FIR coefficients (+1/3 and -1/3 sample) */
static const float cInterM13[32] = {
      -49.0f / 32768.0f,    66.0f / 32768.0f,   -96.0f / 32768.0f,   142.0f / 32768.0f,
     -207.0f / 32768.0f,   294.0f / 32768.0f,  -407.0f / 32768.0f,   553.0f / 32768.0f,
     -739.0f / 32768.0f,   981.0f / 32768.0f, -1304.0f / 32768.0f,  1758.0f / 32768.0f,
    -2452.0f / 32768.0f,  3688.0f / 32768.0f, -6669.0f / 32768.0f, 27072.0f / 32768.0f,
    13496.0f / 32768.0f, -5287.0f / 32768.0f,  3179.0f / 32768.0f, -2182.0f / 32768.0f,
     1587.0f / 32768.0f, -1185.0f / 32768.0f,   893.0f / 32768.0f,  -672.0f / 32768.0f,
      500.0f / 32768.0f,  -366.0f / 32768.0f,   263.0f / 32768.0f,  -183.0f / 32768.0f,
      125.0f / 32768.0f,   -84.0f / 32768.0f,    59.0f / 32768.0f,   -47.0f / 32768.0f
};

/* Exact RP-CELP 120-bit field bitmaps (MSB-first extraction from voiceBits[0..119]) */
static const uint8_t larBits0[5] = { 1, 0, 23, 22, 21 };
static const uint8_t larBits1[5] = { 2, 27, 26, 25, 24 };
static const uint8_t larBits2[4] = { 3, 30, 29, 28 };
static const uint8_t larBits3[4] = { 4, 31, 33, 32 };
static const uint8_t larBits4[4] = { 5, 36, 35, 34 };
static const uint8_t larBits5[3] = { 39, 38, 37 };
static const uint8_t larBits6[3] = { 42, 41, 40 };
static const uint8_t larBits7[3] = { 45, 44, 43 };
static const uint8_t larBits8[3] = { 47, 46, 48 };
static const uint8_t larBits9[3] = { 51, 50, 49 };

static const uint8_t *const larBitTables[10] = {
    larBits0, larBits1, larBits2, larBits3, larBits4,
    larBits5, larBits6, larBits7, larBits8, larBits9
};
static const uint8_t larBitLens[10] = { 5, 5, 4, 4, 4, 3, 3, 3, 3, 3 };

static const uint8_t ltpLagBits[3][8] = {
    { 6,  58, 57, 56, 55, 54, 53, 52 },
    { 11, 79, 78, 77, 76, 75, 81, 80 },
    { 16, 103, 102, 101, 100, 99, 98, 97 }
};
static const uint8_t ltpGainBits[3][3] = {
    { 7,  60, 59 },
    { 12, 83, 82 },
    { 17, 105, 104 }
};
static const uint8_t exGainBits[3][5] = {
    { 8,  63, 62, 61, 64 },
    { 13, 87, 86, 85, 84 },
    { 18, 109, 108, 107, 106 }
};
static const uint8_t exDecBits[3][2] = {
    { 10, 9 },
    { 15, 14 },
    { 20, 19 }
};
static const uint8_t exSphBits0[10] = { 74, 73, 72, 71, 70, 69, 68, 67, 66, 65 };
static const uint8_t exSphBits1[9]  = { 95, 94, 93, 92, 91, 90, 89, 88, 96 };
static const uint8_t exSphBits2[10] = { 111, 110, 119, 118, 117, 116, 115, 114, 113, 112 };

static inline int extractBits(const uint8_t bits[120],
                              const uint8_t *idx, int count)
{
    int r = 0;
    for (int i = 0; i < count; i++) {
        r = (r << 1) | (bits[idx[i]] & 1u);
    }
    return r;
}

static inline float clampf(float x, float lim)
{
    if (x > lim)
        return lim;
    if (x < -lim)
        return -lim;
    return x;
}

static inline float lar2reflApprox(float lar)
{
    float a = fabsf(lar);
    float r;
    if (a < 0.675f)
        r = a;
    else if (a < 1.225f)
        r = 0.5f * a + 0.3375f;
    else
        r = 0.125f * a + 0.796875f;
    return (lar < 0.0f) ? -r : r;
}

static float interM13(const float *t)
{
    float s = 0.0f;
    for (int i = 0; i < 32; i++)
        s += t[i - 15] * cInterM13[i];
    return s;
}

static float inter13(const float *t)
{
    float s = 0.0f;
    for (int i = 0; i < 32; i++)
        s += t[i - 16] * cInterM13[31 - i];
    return s;
}

typedef struct {
    int ilag;
    int igain;
    int dec;
    int iexgain;
    int iph;
    int N;
} rpcelpSub_t;

static void synthLongTerm(float *tab, int stIdx, int len, const rpcelpSub_t *sub)
{
    int ilag = sub->ilag;
    int fr = (ilag + 60) % 3;
    int T0 = (ilag + 61) / 3;
    /* Keep index safe within tab[0..479] (stIdx >= 320, T0 in [20..105]) */
    for (int i = stIdx; i < stIdx + len; i++) {
        int j = i - T0;
        if (j < 16 || j + 16 >= 480)
            continue;
        if (fr == 0)
            tab[i] += tab[j];
        else if (fr == 1)
            tab[i] += inter13(&tab[j]);
        else
            tab[i] += interM13(&tab[j]);
    }
}

static void synthExcitation(float *tab, int stIdx, int len, const rpcelpSub_t *sub)
{
    static const int vpTbl[4] = { 3, 4, 4, 6 };
    static const int qTbl[4]  = { 7, 4, 3, 1 };
    static const int dTbl[4]  = { 8, 12, 15, 56 };

    int dec = sub->dec & 3;
    int vp  = vpTbl[dec];
    int D   = dTbl[dec];
    int Q   = (dec == 0 && sub->N == 48) ? 6 : qTbl[dec];
    int n   = (sub->N == 48) ? 9 : 10;
    int ph  = ((sub->iph >> (n - vp)) & ((1 << vp) - 1)) % D;
    int s   = sub->iph & ((1 << (n - vp)) - 1);

    float g1 = (sub->ilag == 255) ? 0.0f : QBL[sub->igain & 7];
    float g2 = stoGain[sub->iexgain & 31] * 1.0e-5f;

    for (int i = 0; i < len; i++)
        tab[stIdx + i] *= g1;

    for (int i = 0; i < Q && ph < len; i++) {
        if ((s >> (Q - 1 - i)) & 1)
            tab[stIdx + ph] += g2;
        else
            tab[stIdx + ph] -= g2;
        ph += D;
    }
}

static void synthShortTerm(tetrapolRpcelp_t *st, int stIdx, int len,
                           const float larIn[10])
{
    float refl[10];
    for (int i = 0; i < 10; i++)
        refl[i] = lar2reflApprox(larIn[i]) * larDamp[i];

    for (int i = stIdx; i < stIdx + len; i++) {
        float sri = st->tab[i];
        for (int t = 1; t <= 10; t++) {
            float k = refl[10 - t];
            sri -= k * st->stV[10 - t];
            st->stV[11 - t] = clampf(st->stV[10 - t] + k * sri, 1000.0f);
        }
        st->tab2[i] = sri;
        st->stV[0]  = clampf(sri, 1000.0f);
    }
}

void tetrapol_rpcelpReset(tetrapolRpcelp_t *st)
{
    if (st == NULL)
        return;
    memset(st, 0, sizeof(*st));
    st->agcGain = 80000.0f;
}

void tetrapol_rpcelpDecode(tetrapolRpcelp_t *st,
                           const uint8_t voiceBits[120],
                           int16_t pcmOut[TETRAPOL_FRAME_SAMPLES])
{
    if (st == NULL || voiceBits == NULL || pcmOut == NULL)
        return;

    /* Shift 2 previous frames left, zero newest 160-sample frame */
    memmove(st->tab,  st->tab  + 160, sizeof(float) * 320u);
    memmove(st->tab2, st->tab2 + 160, sizeof(float) * 320u);
    memset(st->tab  + 320, 0, sizeof(float) * 160u);
    memset(st->tab2 + 320, 0, sizeof(float) * 160u);

    /* Decode 10 LAR parameters */
    float curLar[10];
    for (int i = 0; i < 10; i++) {
        int nb = larBitLens[i];
        int u  = extractBits(voiceBits, larBitTables[i], nb);
        float lo = larRange[i][0];
        float hi = larRange[i][1];
        curLar[i] = lo + (hi - lo) * ((float)u / (float)((1 << nb) - 1));
    }

    /* Interpolate LAR across the 3 subframes (56, 48, 56 samples) */
    float subLar[3][10];
    for (int i = 0; i < 10; i++) {
        float a = curLar[i];
        float o = st->oldLar[i];
        subLar[0][i] = 0.875f * o + 0.125f * a;
        subLar[1][i] = 0.500f * o + 0.500f * a;
        subLar[2][i] = 0.125f * o + 0.875f * a;
        st->oldLar[i] = a;
    }

    /* Extract LTP & excitation parameters for the 3 subframes */
    rpcelpSub_t subs[3];
    static const int subLens[3] = { 56, 48, 56 };
    static const int subOffs[3] = { 320, 320 + 56, 320 + 56 + 48 };

    for (int s = 0; s < 3; s++) {
        subs[s].N       = subLens[s];
        subs[s].ilag    = extractBits(voiceBits, ltpLagBits[s], 8);
        subs[s].igain   = extractBits(voiceBits, ltpGainBits[s], 3);
        subs[s].dec     = extractBits(voiceBits, exDecBits[s], 2);
        subs[s].iexgain = extractBits(voiceBits, exGainBits[s], 5);
    }
    subs[0].iph = extractBits(voiceBits, exSphBits0, 10);
    subs[1].iph = extractBits(voiceBits, exSphBits1, 9);
    subs[2].iph = extractBits(voiceBits, exSphBits2, 10);

    /* Run LTP + excitation + short-term LPC synthesis */
    for (int s = 0; s < 3; s++) {
        synthLongTerm(st->tab, subOffs[s], subLens[s], &subs[s]);
        synthExcitation(st->tab, subOffs[s], subLens[s], &subs[s]);
        synthShortTerm(st, subOffs[s], subLens[s], subLar[s]);
    }

    /* Soft peak AGC + limiter targeting ~22000 peak (audible, matches DMR/TETRA) */
    const float *out = &st->tab2[320];
    float fMax = 0.0f;
    for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
        float a = fabsf(out[i]);
        if (a > fMax)
            fMax = a;
    }

    st->agcPeaks[st->agcPos] = fMax;
    st->agcPos = (uint8_t)((st->agcPos + 1u) % 25u);
    float wMax = fMax;
    for (int i = 0; i < 25; i++) {
        if (st->agcPeaks[i] > wMax)
            wMax = st->agcPeaks[i];
    }

    float want = (wMax > 1.0e-5f) ? (22000.0f / wMax) : 160000.0f;
    if (want > 240000.0f)
        want = 240000.0f;
    if (want < 8000.0f)
        want = 8000.0f;

    if (want < st->agcGain)
        st->agcGain = want;
    else if (want > 1.06f * st->agcGain)
        st->agcGain *= 1.06f;
    else
        st->agcGain = want;

    for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
        float v = out[i] * st->agcGain;
        /* Soft knee limiter above 26000 to prevent harsh clipping */
        if (v > 26000.0f)
            v = 26000.0f + (v - 26000.0f) * 0.25f;
        else if (v < -26000.0f)
            v = -26000.0f + (v + 26000.0f) * 0.25f;

        if (v > 32767.0f)
            v = 32767.0f;
        else if (v < -32768.0f)
            v = -32768.0f;
        pcmOut[i] = (int16_t)v;
        st->lastPcm[i] = (int16_t)v;
    }
}

void tetrapol_rpcelpConceal(tetrapolRpcelp_t *st,
                            int16_t pcmOut[TETRAPOL_FRAME_SAMPLES],
                            uint8_t lostRun)
{
    if (st == NULL || pcmOut == NULL)
        return;
    static const float decayTbl[5] = { 1.0f, 0.85f, 0.68f, 0.48f, 0.28f };
    float g = (lostRun < 5u) ? decayTbl[lostRun] : 0.0f;
    for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
        int32_t v = (int32_t)((float)st->lastPcm[i] * g);
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        pcmOut[i] = (int16_t)v;
        st->lastPcm[i] = (int16_t)v;
    }
}

#endif /* CONFIG_TETRAPOL */
