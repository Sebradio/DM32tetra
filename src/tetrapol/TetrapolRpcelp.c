/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Fixed-point (integer-only, zero-float, zero-malloc) TETRAPOL 6 kbps
 * RP-CELP speech decoder for C-SKY CK803S (no FPU).
 *
 * Fixed-point scaling:
 *   - Signal domain (tab, stVQ, frameOut): float * 6,400,000
 *     so g2 = stoGain * 1e-5 becomes exactly stoGain * 64 (zero error).
 *   - LAR, reflection coefficients, QBL, damping, FIR: Q15 (1.0 == 32768).
 *   - AGC gain: Q20 (1.0 == 1048576).
 */

#include "tetrapol_rpcelp_q.h"
#include <stddef.h>
#include <string.h>

/* Clamp internal signal to +/- 2^26 (equiv. to +/- 10.49 in float) */
#define TP_SIG_CLAMP 67108864

/* AGC bounds in Q20 corresponding to float [8000, 240000] / 6.4e6 */
#define TP_AGC_INIT_Q20 13107u   /* 80000 / 6.4e6 * 2^20 */
#define TP_AGC_MIN_Q20   1311u   /*  8000 / 6.4e6 * 2^20 */
#define TP_AGC_MAX_Q20  39322u   /* 240000 / 6.4e6 * 2^20 */
#define TP_AGC_IDLE_Q20 26214u   /* 160000 / 6.4e6 * 2^20 */
#define TP_AGC_NOISE_FL    64    /* 1e-5 * 6.4e6 */

/* QBL in Q15: {0.30, 0.45, 0.60, 0.74, 0.86, 0.98, 1.14, 1.23} */
static const int32_t kQblQ15[8] = {
     9830, 14746, 19661, 24248, 28180, 32113, 37356, 40305
};

/* stoGain * 64 (exact integer representation of stoGain * 1e-5 * 6.4e6) */
static const int32_t kStoGainQ[32] = {
         0,    320,    704,   1216,   1728,   2240,   2752,   3264,
      3776,   4544,   5568,   6592,   7616,   9152,  11200,  13248,
     15296,  18368,  22464,  26560,  30656,  36800,  44992,  53184,
     61376,  73664,  90048, 106432, 122816, 147392, 180160, 229312
};

/* larRange in Q15 */
static const int32_t kLarRangeQ15[10][2] = {
    { -53248,  12604 },
    { -23774,  53248 },
    { -44362,  20607 },
    { -13405,  44681 },
    { -23262,  18919 },
    { -15524,  26908 },
    { -26679,  15449 },
    { -16388,  23572 },
    { -23609,  15490 },
    { -10508,  18049 }
};

/* 1 / (1.001 * 1.05^i) for i = 1..10 in Q15 */
static const int32_t kLarDampQ15[10] = {
    31176, 29692, 28278, 26931, 25649,
    24428, 23264, 22156, 21101, 20097
};

/* Exact fractional delay interpolation FIR (+1/3 and -1/3) in Q15 */
static const int32_t kInterM13Q15[32] = {
      -49,    66,   -96,   142,  -207,   294,  -407,   553,
     -739,   981, -1304,  1758, -2452,  3688, -6669, 27072,
    13496, -5287,  3179, -2182,  1587, -1185,   893,  -672,
      500,  -366,   263,  -183,   125,   -84,    59,   -47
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
    {  6,  58,  57,  56,  55,  54,  53,  52 },
    { 11,  79,  78,  77,  76,  75,  81,  80 },
    { 16, 103, 102, 101, 100,  99,  98,  97 }
};
static const uint8_t ltpGainBits[3][3] = {
    {  7,  60,  59 },
    { 12,  83,  82 },
    { 17, 105, 104 }
};
static const uint8_t exGainBits[3][5] = {
    {  8,  63,  62,  61,  64 },
    { 13,  87,  86,  85,  84 },
    { 18, 109, 108, 107, 106 }
};
static const uint8_t exDecBits[3][2] = {
    { 10,  9 },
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

static inline int32_t clamp32(int32_t x, int32_t lim)
{
    if (x > lim)
        return lim;
    if (x < -lim)
        return -lim;
    return x;
}

static inline int32_t mulQ15(int32_t a, int32_t b)
{
    return (int32_t)(((int64_t)a * (int64_t)b) >> 15);
}

/* Piecewise linear LAR -> reflection coefficient approximation, Q15 -> Q15 */
static inline int32_t lar2reflApproxQ15(int32_t larQ15)
{
    int32_t a = (larQ15 < 0) ? -larQ15 : larQ15;
    int32_t r;
    if (a < 22118) {                 /* 0.675 * 32768 */
        r = a;
    } else if (a < 40141) {          /* 1.225 * 32768 */
        r = (a >> 1) + 11059;        /* 0.5*a + 0.3375 */
    } else {
        r = (a >> 3) + 26112;        /* 0.125*a + 0.796875 */
    }
    return (larQ15 < 0) ? -r : r;
}

static int32_t interM13Q(const int32_t *t)
{
    int64_t acc = 0;
    for (int i = 0; i < 32; i++) {
        acc += (int64_t)t[i - 15] * (int64_t)kInterM13Q15[i];
    }
    return (int32_t)(acc >> 15);
}

static int32_t inter13Q(const int32_t *t)
{
    int64_t acc = 0;
    for (int i = 0; i < 32; i++) {
        acc += (int64_t)t[i - 16] * (int64_t)kInterM13Q15[31 - i];
    }
    return (int32_t)(acc >> 15);
}

typedef struct {
    int ilag;
    int igain;
    int dec;
    int iexgain;
    int iph;
    int N;
} rpcelpSub_t;

static void synthLongTermQ(int32_t *tab, int stIdx, int len, const rpcelpSub_t *sub)
{
    int ilag = sub->ilag;
    int fr = (ilag + 60) % 3;
    int T0 = (ilag + 61) / 3;

    for (int i = stIdx; i < stIdx + len; i++) {
        int j = i - T0;
        if (j < 16 || j + 16 >= 480)
            continue;
        if (fr == 0)
            tab[i] += tab[j];
        else if (fr == 1)
            tab[i] += inter13Q(&tab[j]);
        else
            tab[i] += interM13Q(&tab[j]);
    }
}

static void synthExcitationQ(int32_t *tab, int stIdx, int len, const rpcelpSub_t *sub)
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

    int32_t g1Q15 = (sub->ilag == 255) ? 0 : kQblQ15[sub->igain & 7];
    int32_t g2Q   = kStoGainQ[sub->iexgain & 31];

    for (int i = 0; i < len; i++) {
        tab[stIdx + i] = clamp32(mulQ15(tab[stIdx + i], g1Q15), TP_SIG_CLAMP);
    }

    for (int i = 0; i < Q && ph < len; i++) {
        if ((s >> (Q - 1 - i)) & 1)
            tab[stIdx + ph] += g2Q;
        else
            tab[stIdx + ph] -= g2Q;
        ph += D;
    }
}

static void synthShortTermQ(tetrapolRpcelpQ_t *st, int32_t *frameOut,
                            int stIdx, int len, const int32_t larQ15[10])
{
    int32_t reflQ15[10];
    for (int i = 0; i < 10; i++) {
        reflQ15[i] = mulQ15(lar2reflApproxQ15(larQ15[i]), kLarDampQ15[i]);
    }

    for (int i = stIdx; i < stIdx + len; i++) {
        int32_t sri = st->tab[i];
        for (int t = 1; t <= 10; t++) {
            int32_t k = reflQ15[10 - t];
            sri -= mulQ15(k, st->stVQ[10 - t]);
            sri = clamp32(sri, TP_SIG_CLAMP);
            st->stVQ[11 - t] = clamp32(st->stVQ[10 - t] + mulQ15(k, sri), TP_SIG_CLAMP);
        }
        frameOut[i - 320] = sri;
        st->stVQ[0] = clamp32(sri, TP_SIG_CLAMP);
    }
}

void tetrapol_rpcelpQ_reset(tetrapolRpcelpQ_t *st)
{
    if (st == NULL)
        return;
    memset(st, 0, sizeof(*st));
    st->agcGainQ20 = TP_AGC_INIT_Q20;
}

void tetrapol_rpcelpQ_decode(tetrapolRpcelpQ_t *st,
                             const uint8_t voiceBits[120],
                             int16_t pcmOut[TETRAPOL_FRAME_SAMPLES])
{
    if (st == NULL || voiceBits == NULL || pcmOut == NULL)
        return;

    static int32_t frameOut[TETRAPOL_FRAME_SAMPLES]; /* off-stack: saves 640 B */

    /* Shift 2 previous frames left, zero newest 160-sample frame */
    memmove(st->tab, st->tab + 160, sizeof(int32_t) * 320u);
    memset(st->tab + 320, 0, sizeof(int32_t) * 160u);

    /* Decode 10 LAR parameters in Q15 */
    int32_t curLarQ15[10];
    for (int i = 0; i < 10; i++) {
        int nb = larBitLens[i];
        int u  = extractBits(voiceBits, larBitTables[i], nb);
        int32_t lo = kLarRangeQ15[i][0];
        int32_t hi = kLarRangeQ15[i][1];
        int32_t denom = (1 << nb) - 1;
        curLarQ15[i] = lo + (int32_t)(((int64_t)(hi - lo) * u) / denom);
    }

    /* Interpolate LAR across the 3 subframes (56, 48, 56 samples) */
    int32_t subLarQ15[3][10];
    for (int i = 0; i < 10; i++) {
        int32_t a = curLarQ15[i];
        int32_t o = st->oldLarQ15[i];
        subLarQ15[0][i] = (7 * o + a) >> 3;
        subLarQ15[1][i] = (o + a) >> 1;
        subLarQ15[2][i] = (o + 7 * a) >> 3;
        st->oldLarQ15[i] = a;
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
        synthLongTermQ(st->tab, subOffs[s], subLens[s], &subs[s]);
        synthExcitationQ(st->tab, subOffs[s], subLens[s], &subs[s]);
        synthShortTermQ(st, frameOut, subOffs[s], subLens[s], subLarQ15[s]);
    }

    /* Soft peak AGC + limiter targeting ~22000 peak */
    int32_t fMax = 0;
    for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
        int32_t a = (frameOut[i] < 0) ? -frameOut[i] : frameOut[i];
        if (a > fMax)
            fMax = a;
    }

    st->agcPeaks[st->agcPos] = fMax;
    st->agcPos = (uint8_t)((st->agcPos + 1u) % 25u);
    int32_t wMax = fMax;
    for (int i = 0; i < 25; i++) {
        if (st->agcPeaks[i] > wMax)
            wMax = st->agcPeaks[i];
    }

    uint32_t wantQ20 = (wMax > TP_AGC_NOISE_FL)
        ? (uint32_t)(((uint64_t)22000u << 20) / (uint32_t)wMax)
        : TP_AGC_IDLE_Q20;
    if (wantQ20 > TP_AGC_MAX_Q20)
        wantQ20 = TP_AGC_MAX_Q20;
    if (wantQ20 < TP_AGC_MIN_Q20)
        wantQ20 = TP_AGC_MIN_Q20;

    uint32_t maxUpQ20 = (st->agcGainQ20 * 1085u) >> 10; /* ~1.06x release */
    if (wantQ20 < st->agcGainQ20)
        st->agcGainQ20 = wantQ20;
    else if (wantQ20 > maxUpQ20)
        st->agcGainQ20 = maxUpQ20;
    else
        st->agcGainQ20 = wantQ20;

    for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
        int32_t v = (int32_t)(((int64_t)frameOut[i] * (int64_t)st->agcGainQ20) >> 20);
        /* Soft knee limiter above 26000 (slope 1/4) */
        if (v > 26000)
            v = 26000 + ((v - 26000) >> 2);
        else if (v < -26000)
            v = -26000 + ((v + 26000) >> 2);

        if (v > 32767)
            v = 32767;
        else if (v < -32768)
            v = -32768;
        pcmOut[i] = (int16_t)v;
        st->lastPcm[i] = (int16_t)v;
    }
}

void tetrapol_rpcelpQ_conceal(tetrapolRpcelpQ_t *st,
                              int16_t pcmOut[TETRAPOL_FRAME_SAMPLES],
                              uint8_t lostRun)
{
    if (st == NULL || pcmOut == NULL)
        return;
    /* { 1.0, 0.85, 0.68, 0.48, 0.28 } in Q15 */
    static const int32_t decayQ15[5] = { 32768, 27853, 22282, 15729, 9175 };
    int32_t gQ15 = (lostRun < 5u) ? decayQ15[lostRun] : 0;
    for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
        int32_t v = ((int32_t)st->lastPcm[i] * gQ15) >> 15;
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        pcmOut[i] = (int16_t)v;
        st->lastPcm[i] = (int16_t)v;
    }
}
