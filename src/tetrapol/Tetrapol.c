/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Embedded TETRAPOL GMSK 8 kbps demodulator, physical layer, CCH/TCH/TSDU
 * decoder and CCH->TCH call follower, adapted from open-source tetrapol-kit
 * (PAS 0001-2 / PAS 0001-3-2 / PAS 0001-3-3) with zero dynamic allocation.
 */

#include "tetrapol_dm32.h"

#include <stdio.h>
#include <string.h>

#ifndef TETRAPOL_LOCK
#define TETRAPOL_LOCK()   ((void)0)
#define TETRAPOL_UNLOCK() ((void)0)
#endif

#ifdef CONFIG_TETRAPOL_SECTION
#define TETRAPOL_LARGE __attribute__((section(CONFIG_TETRAPOL_SECTION)))
#else
#define TETRAPOL_LARGE
#endif

/* Physical frame geometry (PAS 0001-2): 160 bits = 20 ms at 8000 bit/s */
#define TP_HDR_LEN        8
#define TP_DATA_LEN       152
#define TP_FRAME_LEN      160
#define TP_DATA_LEN1      52
#define TP_DATA_OFFS      (TP_FRAME_LEN / 2)
#define TP_RING_LEN       (6 * TP_FRAME_LEN)
#define TP_MAX_MB_BLOCKS  8

/* Frame types */
#define TP_FT_VOICE       0
#define TP_FT_DATA        1

/* HDLC commands (PAS 0001-3-3) */
#define HDLC_CMD_INFO     0x00
#define HDLC_CMD_UI       0x03
#define HDLC_CMD_UI_CD    0xa3
#define HDLC_CMD_UI_VCH   0xc3
#define HDLC_CMD_UI_P0    0x07

/* LSDU_VCH codops */
#define VCH_D_CHAN_FREE   0x00
#define VCH_D_VOICE_STUFF 0x02
#define VCH_D_START_SPCH  0x03
#define VCH_D_VOICE_STUF2 0x04

/* TSDU codops (PAS 0001-3-2) */
#define TSDU_D_RELEASE        0x0c
#define TSDU_D_RETURN         0x10
#define TSDU_D_REG_ACK        0x22
#define TSDU_D_CALL_SETUP     0x32
#define TSDU_D_CALL_CONNECT   0x34
#define TSDU_D_CALL_START     0x3e
#define TSDU_D_GROUP_ACT      0x55
#define TSDU_D_ECH_ACT        0x56
#define TSDU_D_GROUP_END      0x57
#define TSDU_D_GROUP_IDLE     0x58
#define TSDU_D_GROUP_PAGING   0x5b
#define TSDU_D_CRISIS_NOTIF   0x5d
#define TSDU_D_CONNECT_DCH    0x60
#define TSDU_D_PRIO_GRP_ACT   0x85
#define TSDU_D_OC_ACT         0x86
#define TSDU_D_SYSTEM_INFO    0x90
#define TSDU_D_NEIGH_CELL     0x94
#define TSDU_D_ADD_PARTIC     0x96
#define TSDU_D_CALL_END       0xe2

/* IEIs */
#define IEI_TTI               0x05
#define IEI_KEY_REFERENCE     0x80
#define IEI_KEY_OF_CALL       0x81

/* Follow timeouts (ms) */
#define FOLLOW_NO_VOICE_MS    4500u
#define FOLLOW_VOICE_HANG_MS  6000u
#define VOICE_ACTIVE_HANG_MS  650u
#define CALLER_HOLD_MS        10000u

/* =========================================================================
 * PAS 0001-2 exact tables (scrambling, UHF diff precoding, interleavers)
 * ========================================================================= */

static const uint8_t scrambTable[127] = {
    1, 1, 1, 1, 1, 1, 1, 0,  1, 0, 1, 0, 1, 0, 0, 1,
    1, 0, 0, 1, 1, 1, 0, 1,  1, 1, 0, 1, 0, 0, 1, 0,
    1, 1, 0, 0, 0, 1, 1, 0,  1, 1, 1, 1, 0, 1, 1, 0,
    1, 0, 1, 1, 0, 1, 1, 0,  0, 1, 0, 0, 1, 0, 0, 0,
    1, 1, 1, 0, 0, 0, 0, 1,  0, 1, 1, 1, 1, 1, 0, 0,
    1, 0, 1, 0, 1, 1, 1, 0,  0, 1, 1, 0, 1, 0, 0, 0,
    1, 0, 0, 1, 1, 1, 1, 0,  0, 0, 1, 0, 1, 0, 0, 0,
    0, 1, 1, 0, 0, 0, 0, 0,  1, 0, 0, 0, 0, 0, 0
};

static const uint8_t diffPrecodUhf[TP_DATA_LEN] = {
    1, 1, 1, 1, 1, 1, 1, 2,  1, 1, 2, 1, 1, 2, 1, 1,
    2, 1, 1, 2, 1, 1, 2, 1,  1, 2, 1, 1, 2, 1, 1, 2,
    1, 1, 2, 1, 1, 2, 1, 1,  2, 1, 1, 2, 1, 1, 2, 1,
    1, 2, 1, 1, 2, 1, 1, 2,  1, 1, 2, 1, 1, 2, 1, 1,
    2, 1, 1, 2, 1, 1, 2, 1,  1, 2, 1, 1, 2, 1, 1, 1,
    1, 1, 1, 2, 1, 1, 2, 1,  1, 2, 1, 1, 2, 1, 1, 2,
    1, 1, 2, 1, 1, 2, 1, 1,  2, 1, 1, 2, 1, 1, 2, 1,
    1, 2, 1, 1, 2, 1, 1, 2,  1, 1, 2, 1, 1, 2, 1, 1,
    2, 1, 1, 2, 1, 1, 2, 1,  1, 2, 1, 1, 2, 1, 1, 2,
    1, 1, 2, 1, 1, 2, 1, 1
};

static const uint8_t interleaveVhf[TP_DATA_LEN] = {
     0,  76,  38, 114,  19,  95,  57, 133,
     3,  79,  41, 117,  22,  98,  60, 136,
     6,  82,  44, 120,  25, 101,  63, 139,
     9,  85,  47, 123,  28, 104,  66, 142,
    12,  88,  50, 126,  31, 107,  69, 145,
    15,  91,  53, 129,  34, 110,  72, 148,
    18,  94,  56, 132,  37, 113,  75, 151,
     2,  78,  40, 116,  21,  97,  59, 135,
     5,  81,  43, 119,  24, 100,  62, 138,
     8,  84,  46, 122,  27, 103,  65, 141,
    11,  87,  49, 125,  30, 106,  68, 144,
    14,  90,  52, 128,  33, 109,  71, 147,
    17,  93,  55, 131,  36, 112,  74, 150,
     1,  77,  39, 115,  20,  96,  58, 134,
     4,  80,  42, 118,  23,  99,  61, 137,
     7,  83,  45, 121,  26, 102,  64, 140,
    10,  86,  48, 124,  29, 105,  67, 143,
    13,  89,  51, 127,  32, 108,  70, 146,
    16,  92,  54, 130,  35, 111,  73, 149
};

static const uint8_t interleaveVoiceUhf[TP_DATA_LEN] = {
     1,  77,  38, 114,  20,  96,  59, 135,
     3,  79,  41, 117,  23,  99,  62, 138,
     5,  81,  44, 120,  26, 102,  65, 141,
     8,  84,  47, 123,  29, 105,  68, 144,
    11,  87,  50, 126,  32, 108,  71, 147,
    14,  90,  53, 129,  35, 111,  74, 150,
    17,  93,  56, 132,  37, 113,  73,   4,
     0,  76,  40, 119,  19,  95,  58, 137,
   151,  80,  42, 115,  24, 100,  60, 133,
    12,  88,  48, 121,  30, 106,  66, 139,
    18,  91,  51, 124,  28, 104,  67, 146,
    10,  89,  52, 131,  34, 110,  70, 149,
    13,  97,  57, 130,  36, 112,  75, 148,
     6,  82,  39, 116,  16,  92,  55, 134,
     2,  78,  43, 122,  22,  98,  61, 140,
     9,  85,  45, 118,  27, 103,  63, 136,
    15,  83,  46, 125,  25, 101,  64, 143,
     7,  86,  49, 128,  31, 107,  69, 142,
    21,  94,  54, 127,  33, 109,  72, 145
};

static const uint8_t interleaveDataUhf[TP_DATA_LEN] = {
     1,  77,  38, 114,  20,  96,  59, 135,
     3,  79,  41, 117,  23,  99,  62, 138,
     5,  81,  44, 120,  26, 102,  65, 141,
     8,  84,  47, 123,  29, 105,  68, 144,
    11,  87,  50, 126,  32, 108,  71, 147,
    14,  90,  53, 129,  35, 111,  74, 150,
    17,  93,  56, 132,  37, 112,  76, 148,
     2,  88,  40, 115,  19,  97,  58, 133,
     4,  75,  43, 118,  22, 100,  61, 136,
     7,  85,  46, 121,  25, 103,  64, 139,
    10,  82,  49, 124,  28, 106,  67, 142,
    13,  91,  52, 127,  31, 109,  73, 145,
    16,  94,  55, 130,  34, 113,  70, 151,
     0,  80,  39, 116,  21,  95,  57, 134,
     6,  78,  42, 119,  24,  98,  60, 137,
     9,  83,  45, 122,  27, 101,  63, 140,
    12,  86,  48, 125,  30, 104,  66, 143,
    15,  89,  51, 128,  33, 107,  69, 146,
    18,  92,  54, 131,  36, 110,  72, 149
};

/* =========================================================================
 * Internal decoder state (all large buffers placed in PSRAM)
 * ========================================================================= */

typedef struct {
    uint8_t bits[126]; /* voice: 1+20+2+3+100=126; data: 1+66+2+5+2=76 */
    int     frType;
    int     broken;
    int     syndromes;
    int     bitsFixed;
} tpFrame_t;

typedef struct {
    tpFrame_t frames[TP_MAX_MB_BLOCKS + 1];
    int       fn[TP_MAX_MB_BLOCKS + 1];
    int       nframes;
    int       nerrs;
} tpDataFrame_t;

/* Compact 4-segment UI TSDU reassembler (covers D_SYSTEM_INFO & D_NEIGH_CELL) */
typedef struct {
    bool    used;
    uint8_t segRef;
    uint8_t nSegs;
    uint8_t gotMask;
    uint8_t segLen[4];
    uint8_t segData[4][64];
    uint32_t tickMs;
} tpSegBuf_t;

typedef struct {
    /* GMSK 8 kbps integer demodulator (48 kHz -> 6.0 samples/bit, Q12 phase) */
    int16_t  lpfHist[7];
    uint8_t  lpfPos;
    int32_t  dcEstQ4;
    int32_t  envMaxQ4;
    int32_t  envMinQ4;
    int32_t  prevFiltQ4;
    int32_t  bitPhaseQ12;   /* 0 .. spbQ12 */
    int32_t  spbQ12;        /* samples per bit in Q12 (6 * 4096 = 24576) */
    bool     prevSign;

    /* Physical bit stream ring */
    uint8_t  bitBuf[TP_RING_LEN];
    int      bitBegin;
    int      bitEnd;
    bool     hasSync;
    bool     inverted;
    int      syncErrs;

    /* Scrambling constant (0..127) */
    bool     isUhf;
    int      scr;           /* -1 = auto-detecting */
    int      scrGuess;
    int16_t  scrStat[128];

    /* Multi-block data reassemblers (CCH/SCH and VCH) */
    tpDataFrame_t dfMain;
    tpDataFrame_t dfVch;
    tpSegBuf_t    segBuf[2];

    /* RP-CELP voice synthesizer */
    tetrapolRpcelp_t rpcelp;

    /* Follow / call tracking */
    bool     isFollowTch;
    bool     forcedScrMode;
    uint8_t  voiceLostRun;
    uint8_t  endConfirm;
    uint32_t followStartMs;
    uint32_t lastVoiceFrameMs;
    uint32_t lastCallerMs;
    uint32_t lastTsduMs;
    tetrapolFollowReq_t followReq;
    uint32_t lastFollowSkipMs;
    uint16_t skipGroupId;
    uint16_t skipChanId;

    /* History ring (newest at index 0 via ring head) */
    tetrapolEvent_t history[TETRAPOL_HISTORY_SIZE];
    uint8_t  histHead;
    uint8_t  histCount;

    /* Public status snapshot */
    tetrapolStatus_t status;
} tpState_t;

static tpState_t tp TETRAPOL_LARGE;
static tetrapolAudioCb_t tpAudioCb;
static bool tpInited;

#ifndef TETRAPOL_SAMPLE_RATE_HZ
#define TETRAPOL_SAMPLE_RATE_HZ 32000u
#endif
#if TETRAPOL_SAMPLE_RATE_HZ == 32000u
#define TETRAPOL_SPB_Q12 (4 * 4096) /* 32000 / 8000 = 4.0 samples/bit */
/* 7-tap Blackman-windowed LPF for 32 kHz (fc = 4.8 kHz, Q15 unit gain sum=32768) */
static const int16_t gmskLpfQ15[7] = {
    0, 971, 8008, 14810, 8008, 971, 0
};
#else
#define TETRAPOL_SPB_Q12 (6 * 4096) /* 48000 / 8000 = 6.0 samples/bit */
/* 7-tap Blackman-windowed LPF for 48 kHz (fc ~ 4.8 kHz, Q15 unit gain sum=32768) */
static const int16_t gmskLpfQ15[7] = {
    983, 3768, 7373, 8520, 7373, 3768, 983
};
#endif

/* =========================================================================
 * Bit & CRC helpers (PAS 0001-2 / PAS 0001-3-3)
 * ========================================================================= */

static uint32_t getBitsMsb(int len, const uint8_t *data, int skip)
{
    uint64_t r = 0;
    for (int i = skip / 8; i < (skip + len + 7) / 8; ++i)
        r = (r << 8) | data[i];
    r >>= 7 - ((len + skip - 1) % 8);
    r &= ((uint32_t)(~0u)) >> (32 - len);
    return (uint32_t)r;
}

static void packBitsLsb(uint8_t *bytes, const uint8_t *bits, int offs, int nbits)
{
    bytes += offs / 8;
    offs %= 8;
    while (nbits > 0) {
        while (offs < 8 && nbits > 0) {
            *bytes |= (uint8_t)((*bits & 1u) << offs);
            ++offs;
            --nbits;
            ++bits;
        }
        offs = 0;
        ++bytes;
    }
}

static bool checkFcs16(const uint8_t *data, int nbits)
{
    if (nbits < 32)
        return false;
    uint32_t crc = 0;
    uint8_t b = data[0];
    for (int i = 0; i < 8; ++i) {
        crc = (crc << 1) | (b & 1u);
        b >>= 1;
    }
    b = data[1];
    for (int i = 0; i < 8; ++i) {
        crc = (crc << 1) | (b & 1u);
        b >>= 1;
    }
    crc ^= 0xffffu;
    nbits -= 16;
    data += 2;
    for (; nbits > 0; ++data) {
        b = *data;
        for (int offs = 0; offs < 8 && nbits > 0; ++offs, --nbits) {
            crc = (crc << 1) | (b & 1u);
            b >>= 1;
            if (crc & 0x10000u)
                crc ^= 0x11021u;
        }
    }
    return ((crc ^ 0xffffu) == 0u);
}

static void mkCrc5(uint8_t res[5], const uint8_t *in, int len)
{
    memset(res, 0, 5);
    for (int i = 0; i < len; ++i) {
        uint8_t inv = in[i] ^ res[0];
        res[0] = res[1];
        res[1] = res[2];
        res[2] = res[3] ^ inv;
        res[3] = res[4];
        res[4] = inv;
    }
}

static void mkCrc3(uint8_t res[3], const uint8_t *in, int len)
{
    memset(res, 0, 3);
    for (int i = 0; i < len; ++i) {
        uint8_t inv = in[i] ^ res[0];
        res[0] = res[1];
        res[1] = res[2] ^ inv;
        res[2] = inv;
    }
    res[0] ^= 1u;
    res[1] ^= 1u;
    res[2] ^= 1u;
}

/* =========================================================================
 * Physical frame decoder (PAS 0001-2: descramble, diff, deint, FEC, CRC)
 * ========================================================================= */

static int decodeConvBlock(uint8_t *sol, uint8_t *errs,
                           const uint8_t *in, int solLen)
{
    int mod = 2 * solLen;
    int nerrs = 0;
    for (int i = 0; i < solLen; ++i) {
        int b = 2 * i;
        uint8_t s1 = in[(b + 2) % mod] ^ in[(b + 3) % mod];
        uint8_t s2 = in[(b + 5) % mod] ^ in[(b + 6) % mod] ^ in[(b + 7) % mod];
        sol[i]  = s1;
        errs[i] = s1 ^ s2;
        nerrs  += errs[i];
    }
    return nerrs;
}

static int fixSyndromes(uint8_t *frData, uint8_t *frErrs, int len, int *bitsFixed)
{
    int nerrs = 0;
    for (int i = 0; i < len; ++i) {
        if (!(frErrs[i] |
              frErrs[(i + 1) % len] |
              frErrs[(i + 2) % len] |
              frErrs[(i + 3) % len] |
              (frErrs[(i + 4) % len] ^ 1u) |
              (frErrs[(i + 8) % len] ^ 1u) |
              frErrs[(i + 9) % len] |
              frErrs[(i + 10) % len] |
              frErrs[(i + 11) % len] |
              frErrs[(i + 12) % len])) {
            nerrs += 2 + frErrs[(i + 5) % len] + frErrs[(i + 6) % len] + frErrs[(i + 7) % len];
            *bitsFixed += 2 + frErrs[(i + 6) % len];
            frData[(i + 6) % len] ^= 1u;
            frData[(i + 7) % len] ^= frErrs[(i + 6) % len];
            frData[(i + 8) % len] ^= 1u;
            frErrs[(i + 4) % len] = 0;
            frErrs[(i + 5) % len] = 0;
            frErrs[(i + 6) % len] = 0;
            frErrs[(i + 7) % len] = 0;
            frErrs[(i + 8) % len] = 0;
            i += 6;
            continue;
        }
        if (!(frErrs[i] |
              frErrs[(i + 1) % len] |
              frErrs[(i + 2) % len] |
              (frErrs[(i + 3) % len] ^ 1u) |
              (frErrs[(i + 6) % len] ^ 1u) |
              frErrs[(i + 7) % len] |
              frErrs[(i + 8) % len] |
              frErrs[(i + 9) % len])) {
            nerrs += 2 + frErrs[(i + 4) % len] + frErrs[(i + 5) % len];
            *bitsFixed += 2;
            frData[(i + 5) % len] ^= 1u;
            frData[(i + 6) % len] ^= 1u;
            frErrs[(i + 3) % len] = 0;
            frErrs[(i + 4) % len] = 0;
            frErrs[(i + 5) % len] = 0;
            frErrs[(i + 6) % len] = 0;
            i += 4;
            continue;
        }
        if (!(frErrs[i] |
              frErrs[(i + 1) % len] |
              (frErrs[(i + 2) % len] ^ 1u) |
              (frErrs[(i + 4) % len] ^ 1u) |
              frErrs[(i + 5) % len] |
              frErrs[(i + 6) % len])) {
            nerrs += 2 + frErrs[(i + 3) % len];
            *bitsFixed += 1;
            frData[(i + 4) % len] ^= 1u;
            frErrs[(i + 2) % len] = 0;
            frErrs[(i + 3) % len] = 0;
            frErrs[(i + 4) % len] = 0;
            i += 4;
            continue;
        }
    }
    return nerrs;
}

static void decodePhyFrame(tpFrame_t *fr, const uint8_t raw152[TP_DATA_LEN],
                           bool isUhf, int scr)
{
    uint8_t tmp[TP_DATA_LEN];
    uint8_t deint[TP_DATA_LEN];
    uint8_t errs[TP_DATA_LEN];

    fr->bitsFixed = 0;

    if (scr == 0) {
        memcpy(tmp, raw152, TP_DATA_LEN);
    } else {
        for (int k = 0; k < TP_DATA_LEN; ++k)
            tmp[k] = raw152[k] ^ scrambTable[(k + scr) % 127];
    }

    if (isUhf) {
        for (int j = TP_DATA_LEN - 1; j > 0; --j)
            tmp[j] ^= tmp[j - diffPrecodUhf[j]];
    }

    const uint8_t *t1 = isUhf ? interleaveDataUhf : interleaveVhf;
    for (int j = 0; j < TP_DATA_LEN1; ++j)
        deint[j] = tmp[t1[j]];

    fr->broken = decodeConvBlock(fr->bits, errs, deint, 26);
    fr->syndromes = fr->broken;

    if (fr->broken > 0) {
        fr->broken -= fixSyndromes(fr->bits, errs, 26, &fr->bitsFixed);
        if (fr->broken > 0)
            return;
    }

    fr->frType = fr->bits[0] ? TP_FT_DATA : TP_FT_VOICE;

    const uint8_t *t2 = isUhf
        ? ((fr->frType == TP_FT_DATA) ? interleaveDataUhf : interleaveVoiceUhf)
        : interleaveVhf;
    for (int j = TP_DATA_LEN1; j < TP_DATA_LEN; ++j)
        deint[j] = tmp[t2[j]];

    if (fr->frType == TP_FT_VOICE) {
        memcpy(fr->bits + 26, deint + 52, 100);
        uint8_t crc[3];
        mkCrc3(crc, fr->bits, 23);
        fr->broken = (memcmp(fr->bits + 23, crc, 3) == 0) ? 0 : -1;
        return;
    }

    fr->broken = decodeConvBlock(fr->bits + 26, errs + 26, deint + 52, 50);
    fr->syndromes += fr->broken;
    if (fr->broken > 0) {
        fr->broken -= fixSyndromes(fr->bits + 26, errs + 26, 50, &fr->bitsFixed);
        if (fr->broken > 0)
            return;
    }

    uint8_t crc5[5];
    mkCrc5(crc5, fr->bits, 69);
    fr->broken = (memcmp(fr->bits + 69, crc5, 5) == 0) ? 0 : -1;
}

/* =========================================================================
 * Multi-block data_frame reassembly (PAS 0001-3-3)
 * ========================================================================= */

static void dfReset(tpDataFrame_t *df)
{
    df->nframes = 0;
    df->nerrs   = 0;
}

static bool dfCheckParity(tpDataFrame_t *df)
{
    for (int i = 3; i < 3 + 64; ++i) {
        uint8_t p = 0;
        for (int f = 0; f < df->nframes; ++f)
            p ^= df->frames[f].bits[1 + i];
        if (p != 0)
            return false;
    }
    return true;
}

static void dfFixParity(tpDataFrame_t *df)
{
    int errIdx = 0;
    for (int f = 0; f < df->nframes; ++f) {
        if (df->frames[f].broken) {
            errIdx = f;
            break;
        }
    }
    if (errIdx == df->nframes - 1)
        return;
    for (int i = 1; i < 67; ++i) {
        uint8_t bit = 0;
        for (int f = 0; f < df->nframes; ++f) {
            if (f != errIdx)
                bit ^= df->frames[f].bits[1 + i];
        }
        df->frames[errIdx].bits[1 + i] = bit;
    }
}

static int dfCheckMulti(tpDataFrame_t *df)
{
    if (df->nerrs) {
        dfFixParity(df);
    } else if (!dfCheckParity(df)) {
        dfReset(df);
        return -1;
    }
    return 1;
}

static int dfPushFrame(tpDataFrame_t *df, const tpFrame_t *fr);

static int dfPushRetry(tpDataFrame_t *df, const tpFrame_t *fr)
{
    int r = dfPushFrame(df, fr);
    if (r == 0)
        return -1;
    if (r == 1)
        return 2;
    return r;
}

static int dfPushFrame(tpDataFrame_t *df, const tpFrame_t *fr)
{
    if (df->nframes >= TP_MAX_MB_BLOCKS + 1)
        dfReset(df);

    df->nerrs += fr->broken ? 1 : 0;
    if (df->nerrs > 1) {
        dfReset(df);
        return -1;
    }

    int fn = fr->bits[1] | (fr->bits[2] << 1);
    df->fn[df->nframes] = fr->broken ? -1 : fn;
    memcpy(&df->frames[df->nframes], fr, sizeof(*fr));
    df->nframes++;

    if (df->nframes == 1) {
        if (fr->broken)
            return 0;
        if (fn == 0)
            return 1;
        if (fn != 1) {
            dfReset(df);
            return -1;
        }
        return 0;
    }

    int fnPrev = df->fn[df->nframes - 2];
    bool errPrev = (df->frames[df->nframes - 2].broken != 0);

    if (df->nframes == 2) {
        if (fr->broken) {
            if (fnPrev != 1) {
                dfReset(df);
                return -1;
            }
            return 0;
        }
        if (fn == 3) {
            if (errPrev) {
                dfReset(df);
                return -1;
            }
            return 1;
        }
        if (fn != 2) {
            dfReset(df);
            return dfPushRetry(df, fr);
        }
        return 0;
    }

    if (df->nframes == 3) {
        if (fr->broken)
            return 0;
        if (fn != 2 && fn != 3) {
            dfReset(df);
            return dfPushRetry(df, fr);
        }
        return 0;
    }

    if (fr->broken) {
        if (fnPrev == 2)
            return dfCheckMulti(df);
        return 0;
    }

    if (fn == 3) {
        if (fnPrev != 3 && !errPrev) {
            dfReset(df);
            return -1;
        }
        return 0;
    }
    if (fn == 2) {
        if (fnPrev != 3 && !errPrev) {
            dfReset(df);
            return -1;
        }
        return 0;
    }
    if (fn == 1) {
        if (fnPrev != 2 && !errPrev) {
            dfReset(df);
            return -1;
        }
        return dfCheckMulti(df);
    }

    dfReset(df);
    return dfPushRetry(df, fr);
}

static int dfGetBytes(tpDataFrame_t *df, uint8_t out[8 * TP_MAX_MB_BLOCKS])
{
    int nf = (df->nframes <= 2) ? df->nframes : (df->nframes - 1);
    if (nf > TP_MAX_MB_BLOCKS)
        nf = TP_MAX_MB_BLOCKS;
    memset(out, 0, (size_t)(8 * nf));
    for (int f = 0; f < nf; ++f)
        packBitsLsb(out, &df->frames[f].bits[1 + 2], 64 * f, 64);
    dfReset(df);
    return nf * 64;
}

/* =========================================================================
 * Event history & Channel-ID -> Frequency conversion
 * ========================================================================= */

uint32_t tetrapol_channelToFreq(uint16_t channelId, uint8_t plan)
{
    switch (plan) {
        case TETRAPOL_PLAN_UHF_12K5:
            return 368640000u + (uint32_t)channelId * 12500u;
        case TETRAPOL_PLAN_400_12K5:
            return 400000000u + (uint32_t)channelId * 12500u;
        case TETRAPOL_PLAN_INPT_10K:
        default:
            /* France INPT 380-400 MHz (10 kHz raster + 5 kHz offset) */
            return 368645000u + (uint32_t)channelId * 10000u;
    }
}

uint16_t tetrapol_freqToChannel(uint32_t freqHz, uint8_t plan)
{
    uint32_t base, step;
    switch (plan) {
        case TETRAPOL_PLAN_UHF_12K5:
            base = 368640000u; step = 12500u; break;
        case TETRAPOL_PLAN_400_12K5:
            base = 400000000u; step = 12500u; break;
        case TETRAPOL_PLAN_INPT_10K:
        default:
            base = 368645000u; step = 10000u; break;
    }
    if (freqHz < base)
        return 0u;
    uint32_t ch = (freqHz - base + (step / 2u)) / step;
    return (ch <= 4095u) ? (uint16_t)ch : 0u;
}

static bool isValidFollowFreq(uint32_t hz)
{
    return (hz >= 370000000u && hz <= 480000000u) ||
           (hz >= 68000000u  && hz <= 174000000u);
}

static void pushHistory(uint8_t kind, bool encrypted, uint16_t groupId,
                        uint16_t channelId, uint32_t freqHz, uint8_t scr,
                        uint32_t nowMs)
{
    /* Avoid flooding identical back-to-back activations within 3 seconds */
    if (tp.histCount > 0u) {
        const tetrapolEvent_t *last = &tp.history[tp.histHead];
        if (last->kind == kind && last->groupId == groupId &&
            last->channelId == channelId && (nowMs - last->tickMs) < 3000u) {
            return;
        }
    }
    tp.histHead = (uint8_t)((tp.histHead + TETRAPOL_HISTORY_SIZE - 1u) % TETRAPOL_HISTORY_SIZE);
    tetrapolEvent_t *e = &tp.history[tp.histHead];
    e->kind      = kind;
    e->encrypted = encrypted;
    e->groupId   = groupId;
    e->channelId = channelId;
    e->freqHz    = freqHz;
    e->bsId      = tp.status.bsId;
    e->rswId     = tp.status.rswId;
    e->scr       = scr;
    e->tickMs    = nowMs;
    snprintf(e->caller, sizeof(e->caller), "%s", tp.status.lastCaller);
    if (tp.histCount < TETRAPOL_HISTORY_SIZE)
        tp.histCount++;
    tp.status.historyCount = tp.histCount;
}

/* Decode PAS 0001-3-2 RFSI (RRR-F-SS-III) or PABX caller identity */
static bool decodeCallerAddr(const uint8_t *d, int avail, char out[16])
{
    if (avail < 1 || d == NULL || out == NULL)
        return false;
    uint8_t cna = (uint8_t)getBitsMsb(3, d, 1);
    if (cna == 1u && avail >= 5) {
        /* ADDRESS_CNA_RFSI: 9 decimal BCD nibbles starting at bit 4 -> RRR-F-SS-III */
        uint8_t n[9];
        for (int i = 0; i < 9; ++i) {
            n[i] = (uint8_t)getBitsMsb(4, d, 4 + 4 * i);
            if (n[i] > 9u)
                return false;
        }
        out[0]  = (char)('0' + n[0]);
        out[1]  = (char)('0' + n[1]);
        out[2]  = (char)('0' + n[2]);
        out[3]  = '-';
        out[4]  = (char)('0' + n[3]);
        out[5]  = '-';
        out[6]  = (char)('0' + n[4]);
        out[7]  = (char)('0' + n[5]);
        out[8]  = '-';
        out[9]  = (char)('0' + n[6]);
        out[10] = (char)('0' + n[7]);
        out[11] = (char)('0' + n[8]);
        out[12] = '\0';
        return true;
    }
    if (cna == 3u && avail >= 2) {
        /* ADDRESS_CNA_PABX: length in low nibble of d[0], BCD digits from d[1] */
        int cnt = (int)getBitsMsb(4, d, 4);
        if (cnt > 12) cnt = 12;
        if (cnt > 0 && avail >= 1 + (cnt + 1) / 2) {
            int pos = 0;
            for (int i = 0; i < cnt && pos < 15; ++i) {
                uint8_t dig = (uint8_t)getBitsMsb(4, d, 8 + 4 * i);
                if (dig <= 9u)
                    out[pos++] = (char)('0' + dig);
            }
            out[pos] = '\0';
            return (pos > 0);
        }
    }
    return false;
}

static void decodeCellId1(const uint8_t *d, uint8_t *bsOut, uint8_t *rswOut)
{
    uint32_t fmt = getBitsMsb(2, d, 0);
    if (fmt == 0u) {
        *bsOut  = (uint8_t)getBitsMsb(6, d, 2);
        *rswOut = (uint8_t)getBitsMsb(4, d, 8);
    } else if (fmt == 1u) {
        *rswOut = (uint8_t)getBitsMsb(6, d, 2);
        *bsOut  = (uint8_t)getBitsMsb(4, d, 8);
    }
}

/* =========================================================================
 * TSDU parser (PAS 0001-3-2)
 * ========================================================================= */

static void handleTsdu(const uint8_t *data, int len, uint32_t nowMs)
{
    if (len < 1)
        return;

    uint8_t codop = data[0];
    tp.status.tsduCount++;
    tp.status.lastActivityMs = nowMs;
    tp.lastTsduMs = nowMs;

    switch (codop) {
        case TSDU_D_SYSTEM_INFO: {
            if (len < 9)
                break;
            uint8_t cellState = data[1];
            uint8_t mode = (uint8_t)((cellState >> 5) & 0x07u);
            tp.status.cellMode = mode;
            tp.status.isCch = true;

            if (mode == 0u && len >= 17) {
                tp.status.countryCode = data[3];
                tp.status.netId       = (uint8_t)((data[4] >> 4) & 0x0Fu);
                tp.status.bnId        = data[6];
                decodeCellId1(&data[7], &tp.status.bsId, &tp.status.rswId);
                tp.status.cellBn      = (uint16_t)getBitsMsb(12, &data[8], 4);
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo),
                         "CCH BN%u BS%u-%u",
                         (unsigned)tp.status.bnId,
                         (unsigned)tp.status.bsId,
                         (unsigned)tp.status.rswId);
            } else {
                tp.status.bnId = data[3];
                uint32_t fmt = getBitsMsb(2, &data[1], 8);
                if (fmt == 0u) {
                    tp.status.bsId  = (uint8_t)getBitsMsb(6, &data[1], 10);
                    tp.status.rswId = (uint8_t)getBitsMsb(4, &data[1], 4);
                } else if (fmt == 1u) {
                    tp.status.rswId = (uint8_t)getBitsMsb(6, &data[1], 10);
                    tp.status.bsId  = (uint8_t)getBitsMsb(4, &data[1], 4);
                }
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo),
                         "CCH M%u BS%u-%u",
                         (unsigned)mode,
                         (unsigned)tp.status.bsId,
                         (unsigned)tp.status.rswId);
            }
            break;
        }

        case TSDU_D_GROUP_ACT:
        case TSDU_D_ECH_ACT:
        case TSDU_D_PRIO_GRP_ACT:
        case TSDU_D_OC_ACT: {
            if (len < 9)
                break;
            uint16_t grpId   = (uint16_t)getBitsMsb(12, data + 1, 4);
            uint16_t chanId  = (uint16_t)getBitsMsb(12, data + 4, 4);
            uint8_t  dScr    = data[7] & 0x7Fu;
            uint8_t  keyRef  = data[8];
            uint8_t  keyIdx  = keyRef & 0x0Fu;
            /* key_index 0 = clear, 15 = SwMI-decided (treat as clear until TCH says otherwise) */
            bool     enc     = (keyIdx != 0u && keyIdx != 15u);
            uint32_t tchHz   = tetrapol_channelToFreq(chanId, tp.status.bandPlan);

            tp.status.activeGroup   = grpId;
            tp.status.activeChannel = chanId;
            tp.status.encrypted     = enc;

            if (enc)
                tp.status.encSkipped++;

            if (len >= 11 && data[9] == IEI_TTI) {
                /* PAS 0001-3-2: IEI_TTI carries an address_t (RFSI RRR-F-SS-III or PABX) */
                char caller[16];
                if (decodeCallerAddr(&data[10], len - 10, caller)) {
                    snprintf(tp.status.lastCaller, sizeof(tp.status.lastCaller),
                             "%s", caller);
                    tp.lastCallerMs = nowMs;
                } else if (len >= 12) {
                    uint16_t tti = (uint16_t)getBitsMsb(12, &data[10], 4);
                    if (tti != 0u && tti != 0x0FFFu) {
                        tp.status.activeTti = tti;
                        tp.lastCallerMs = nowMs;
                        if (tp.status.lastCaller[0] == '\0')
                            snprintf(tp.status.lastCaller, sizeof(tp.status.lastCaller),
                                     "TTI %u", (unsigned)tti);
                    }
                }
            }

            snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo),
                     "GRP %u CH%u %s",
                     (unsigned)grpId, (unsigned)chanId, enc ? "ENC" : "CLR");
            pushHistory(TETRAPOL_EVT_GRP_ACT, enc, grpId, chanId, tchHz, dScr, nowMs);

            /* Trigger CCH -> TCH Follow when on home CCH and call is allowed */
            if (!tp.isFollowTch && tp.status.followEn &&
                (!tp.status.skipEnc || !enc) &&
                isValidFollowFreq(tchHz) &&
                tchHz != tp.status.homeFreqHz) {
                /* Respect user manual skip for 12 seconds */
                bool skipped = (tp.lastFollowSkipMs != 0u) &&
                               ((nowMs - tp.lastFollowSkipMs) < 12000u) &&
                               (tp.skipGroupId == grpId && tp.skipChanId == chanId);
                if (!skipped) {
                    tp.followReq.active       = true;
                    tp.followReq.returnHome   = false;
                    tp.followReq.targetFreqHz = tchHz;
                    tp.followReq.channelId    = chanId;
                    tp.followReq.groupId      = grpId;
                    tp.followReq.scr          = dScr;
                    tp.followReq.hasScr       = (dScr > 0u && dScr < 127u);
                }
            }
            break;
        }

        case TSDU_D_CALL_CONNECT: {
            if (len < 7)
                break;
            uint16_t chanId = (uint16_t)getBitsMsb(12, data + 2, 4);
            uint8_t  dScr   = data[5] & 0x7Fu;
            uint8_t  keyIdx = data[6] & 0x0Fu;
            bool     enc    = (keyIdx != 0u);
            uint32_t tchHz  = tetrapol_channelToFreq(chanId, tp.status.bandPlan);

            tp.status.activeChannel = chanId;
            tp.status.encrypted     = enc;
            if (enc)
                tp.status.encSkipped++;

            snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo),
                     "CALL CH%u %s", (unsigned)chanId, enc ? "ENC" : "CLR");
            pushHistory(TETRAPOL_EVT_CALL_CONN, enc, 0u, chanId, tchHz, dScr, nowMs);

            if (!tp.isFollowTch && tp.status.followEn &&
                (!tp.status.skipEnc || !enc) &&
                isValidFollowFreq(tchHz) &&
                tchHz != tp.status.homeFreqHz) {
                tp.followReq.active       = true;
                tp.followReq.returnHome   = false;
                tp.followReq.targetFreqHz = tchHz;
                tp.followReq.channelId    = chanId;
                tp.followReq.groupId      = 0u;
                tp.followReq.scr          = dScr;
                tp.followReq.hasScr       = (dScr > 0u && dScr < 127u);
            }
            break;
        }

        case TSDU_D_CALL_START: {
            bool enc = false;
            int pos = 1;
            while (pos < len) {
                uint8_t iei = data[pos++];
                if (iei == IEI_KEY_REFERENCE && pos < len) {
                    uint8_t kr = data[pos++];
                    enc = ((kr & 0x0Fu) != 0u);
                } else if (iei == IEI_KEY_OF_CALL && pos < len) {
                    uint8_t klen = data[pos++];
                    enc = true;
                    pos += klen;
                } else {
                    break;
                }
            }
            tp.status.encrypted = enc;
            if (enc) {
                tp.status.voiceActive = false;
                tp.status.encSkipped++;
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo), "TCH CHIFFRE");
                if (tp.isFollowTch && tp.status.skipEnc) {
                    tp.followReq.active     = false;
                    tp.followReq.returnHome = true;
                }
            } else {
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo), "TCH CLAIR");
            }
            break;
        }

        case TSDU_D_GROUP_PAGING: {
            if (len < 5)
                break;
            uint16_t grpId  = (uint16_t)getBitsMsb(12, data + 1, 4);
            bool     enc    = ((data[4] & 0x0Fu) != 0u);
            tp.status.activeGroup = grpId;
            snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo),
                     "PAGE GRP %u %s", (unsigned)grpId, enc ? "ENC" : "CLR");
            pushHistory(TETRAPOL_EVT_PAGING, enc, grpId, 0u, tp.status.activeFreqHz,
                        (uint8_t)(tp.scr >= 0 ? tp.scr : 0), nowMs);
            break;
        }

        case TSDU_D_NEIGH_CELL: {
            if (len < 3)
                break;
            uint8_t cnt = data[1] & 0x0Fu;
            if (cnt > TETRAPOL_MAX_NEIGHBOURS)
                cnt = TETRAPOL_MAX_NEIGHBOURS;
            if (len < 3 + 3 * (int)cnt)
                break;
            tp.status.nNeighbours = cnt;
            for (uint8_t i = 0u; i < cnt; ++i) {
                const uint8_t *p = data + 3 + 3 * i;
                uint8_t  bnNb = (uint8_t)getBitsMsb(4, p, 0);
                uint16_t chId = (uint16_t)getBitsMsb(12, p, 4);
                tp.status.neighbours[i].bnNb      = bnNb;
                tp.status.neighbours[i].channelId = chId;
                tp.status.neighbours[i].freqHz    = tetrapol_channelToFreq(chId, tp.status.bandPlan);
            }
            break;
        }

        case TSDU_D_GROUP_END:
        case TSDU_D_GROUP_IDLE:
        case TSDU_D_RELEASE:
        case TSDU_D_RETURN:
        case TSDU_D_CALL_END: {
            tp.status.voiceActive = false;
            snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo), "FIN APPEL");
            if (tp.isFollowTch) {
                tp.followReq.active     = false;
                tp.followReq.returnHome = true;
            }
            break;
        }

        case TSDU_D_CALL_SETUP: {
            char caller[16];
            bool ok = (len >= 7 && decodeCallerAddr(data + 2, len - 2, caller)) ||
                      (len >= 6 && decodeCallerAddr(data + 1, len - 1, caller));
            if (ok) {
                snprintf(tp.status.lastCaller, sizeof(tp.status.lastCaller), "%s", caller);
                tp.lastCallerMs = nowMs;
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo), "ID %s", caller);
                pushHistory(TETRAPOL_EVT_VOICE, tp.status.encrypted,
                            tp.status.activeGroup, tp.status.activeChannel,
                            tp.status.activeFreqHz,
                            (uint8_t)(tp.scr >= 0 ? tp.scr : 0), nowMs);
            }
            break;
        }

        case TSDU_D_ADD_PARTIC: {
            char caller[16];
            if (len >= 7 && decodeCallerAddr(data + 2, len - 2, caller)) {
                snprintf(tp.status.lastCaller, sizeof(tp.status.lastCaller), "%s", caller);
                tp.lastCallerMs = nowMs;
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo), "ID %s", caller);
                pushHistory(TETRAPOL_EVT_VOICE, tp.status.encrypted,
                            tp.status.activeGroup, tp.status.activeChannel,
                            tp.status.activeFreqHz,
                            (uint8_t)(tp.scr >= 0 ? tp.scr : 0), nowMs);
            }
            break;
        }

        case TSDU_D_CRISIS_NOTIF: {
            char caller[16];
            if (len >= 6 && decodeCallerAddr(data + 1, len - 1, caller)) {
                snprintf(tp.status.lastCaller, sizeof(tp.status.lastCaller), "%s", caller);
                tp.lastCallerMs = nowMs;
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo), "URG %s", caller);
            }
            break;
        }

        case TSDU_D_REG_ACK: {
            char caller[16];
            if (len >= 14 && decodeCallerAddr(data + 4, len - 4, caller)) {
                uint16_t grpId = (uint16_t)getBitsMsb(12, data + 12, 0);
                snprintf(tp.status.lastCaller, sizeof(tp.status.lastCaller), "%s", caller);
                tp.lastCallerMs = nowMs;
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo),
                         "REG %s G%u", caller, (unsigned)grpId);
            }
            break;
        }

        case TSDU_D_CONNECT_DCH: {
            if (len >= 6) {
                uint16_t chId = (uint16_t)getBitsMsb(12, data + 2, 4);
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo),
                         "DCH CH%u", (unsigned)chId);
            }
            break;
        }

        default:
            break;
    }
}

/* =========================================================================
 * HDLC + TPDU parser (unsegmented & 2..4-segment UI TSDUs)
 * ========================================================================= */

static void handleHdlcBytes(const uint8_t *raw, int nbits, uint32_t nowMs)
{
    if (nbits < 40 || !checkFcs16(raw, nbits))
        return;

    int payloadBits = nbits - 40; /* strip 3B HDLC hdr + 2B FCS */
    int payloadBytes = payloadBits / 8;
    if (payloadBytes < 2)
        return;

    uint8_t cmd = raw[2];
    const uint8_t *p = raw + 3;

    /* VCH in-band voice control (D_CHANNEL_FREE / D_START_SPEECH) */
    if (cmd == HDLC_CMD_UI_VCH) {
        uint8_t vchCodop = p[0];
        if (vchCodop == VCH_D_CHAN_FREE) {
            tp.endConfirm++;
            if (tp.endConfirm >= 2u) {
                tp.status.voiceActive = false;
                if (tp.isFollowTch) {
                    tp.followReq.active     = false;
                    tp.followReq.returnHome = true;
                }
            }
        } else if (vchCodop == VCH_D_START_SPCH) {
            tp.endConfirm = 0u;
            tp.status.lastActivityMs = nowMs;
            if (!tp.status.encrypted)
                snprintf(tp.status.lastInfo, sizeof(tp.status.lastInfo), "PAROLE TCH");
        }
        return;
    }

    /* Ignore CD frames */
    if (cmd == HDLC_CMD_UI_CD)
        return;

    /* Capture non-broadcast HDLC TTI address if present (addr: z=bit0, y=bits1..3, x=bits4..15) */
    uint8_t addrY = (uint8_t)getBitsMsb(3, raw, 1);
    uint16_t addrX = (uint16_t)getBitsMsb(12, raw, 4);
    if (addrX != 0u && addrX != 0x0FFFu && !(addrY == 7u && addrX == 0x0FFFu)) {
        tp.status.activeTti = addrX;
        tp.lastCallerMs = nowMs;
    }

    /* Unnumbered UI (0x03/0x13) or Information (bit0 == 0) */
    bool isUi   = ((cmd & 0xefu) == HDLC_CMD_UI);
    bool isInfo = ((cmd & 0x01u) == HDLC_CMD_INFO);
    if (!isUi && !isInfo)
        return;

    /* Connected Information frame TPDU (PAS 0001-3-3): 2-byte header + optional length byte */
    if (isInfo) {
        if (payloadBytes < 3)
            return;
        uint8_t ext  = (uint8_t)((p[0] >> 7) & 1u);
        uint8_t seg  = (uint8_t)((p[0] >> 6) & 1u);
        uint8_t dBit = (uint8_t)((p[0] >> 5) & 1u);
        uint8_t code = (uint8_t)(p[0] & 0x1Fu);
        if (ext == 0u && seg == 0u && dBit != 0u) {
            int tLen = p[2];
            const uint8_t *tPtr = p + 3;
            int avail = payloadBytes - 3;
            if (tLen > avail)
                tLen = avail;
            /* CR TPDU (code_prefix == 0x00) carries 2 extra bytes before TSDU */
            if ((code & 0x18u) == 0x00u && tLen > 2) {
                tPtr += 2;
                tLen -= 2;
            }
            if (tLen > 0)
                handleTsdu(tPtr, tLen, nowMs);
        }
        return;
    }

    /* Unnumbered UI TPDU header: bit0=ext, bit1=seg, bits2..3=prio, bits4..7=tsap */
    uint8_t hdr0 = p[0];
    uint8_t ext  = (uint8_t)((hdr0 >> 7) & 1u);
    uint8_t seg  = (uint8_t)((hdr0 >> 6) & 1u);

    /* Unsegmented UI TPDU (PAS 0001-3-3 §9.5.1.2):
     * Frames > 3 bytes carry an explicit 1-byte length at p[1] and TSDU at p+2! */
    if (ext == 0u && seg == 0u) {
        if (payloadBytes > 3) {
            int tLen = p[1];
            int avail = payloadBytes - 2;
            if (tLen > avail)
                tLen = avail;
            if (tLen > 0)
                handleTsdu(p + 2, tLen, nowMs);
        } else if (payloadBytes > 1) {
            handleTsdu(p + 1, payloadBytes - 1, nowMs);
        }
        return;
    }

    /* Segmented UI TPDU (up to 4 segments, e.g. D_SYSTEM_INFO / D_NEIGH_CELL) */
    if (ext == 1u && payloadBytes >= 4) {
        uint8_t ext1   = (uint8_t)((p[1] >> 7) & 1u);
        uint8_t segRef = (uint8_t)(p[1] & 0x7Fu);
        if (!ext1)
            return;
        uint8_t ext2   = (uint8_t)((p[2] >> 7) & 1u);
        uint8_t pktNum = (uint8_t)(p[2] & 0x3Fu);
        if (ext2 || pktNum >= 4u)
            return;

        /* Find or allocate slot for segRef */
        tpSegBuf_t *sb = NULL;
        for (int i = 0; i < 2; ++i) {
            if (tp.segBuf[i].used && tp.segBuf[i].segRef == segRef) {
                sb = &tp.segBuf[i];
                break;
            }
        }
        if (sb == NULL) {
            int slot = (!tp.segBuf[0].used) ? 0 :
                       (!tp.segBuf[1].used) ? 1 :
                       ((tp.segBuf[0].tickMs <= tp.segBuf[1].tickMs) ? 0 : 1);
            sb = &tp.segBuf[slot];
            memset(sb, 0, sizeof(*sb));
            sb->used   = true;
            sb->segRef = segRef;
        }
        sb->tickMs = nowMs;

        int n;
        const uint8_t *segSrc;
        if (seg == 0u) {
            /* Last segment carries explicit length byte at p[3] */
            n = p[3];
            if (n > payloadBytes - 4 || n > 64) {
                sb->used = false;
                return;
            }
            segSrc = p + 4;
            sb->nSegs = (uint8_t)(pktNum + 1u);
        } else {
            n = payloadBytes - 3;
            if (n <= 0 || n > 64) {
                sb->used = false;
                return;
            }
            segSrc = p + 3;
        }

        memcpy(sb->segData[pktNum], segSrc, (size_t)n);
        sb->segLen[pktNum] = (uint8_t)n;
        sb->gotMask |= (uint8_t)(1u << pktNum);

        if (sb->nSegs > 0u && sb->nSegs <= 4u) {
            uint8_t needMask = (uint8_t)((1u << sb->nSegs) - 1u);
            if ((sb->gotMask & needMask) == needMask) {
                uint8_t full[256];
                int fullLen = 0;
                for (uint8_t k = 0u; k < sb->nSegs; ++k) {
                    if (fullLen + sb->segLen[k] <= (int)sizeof(full)) {
                        memcpy(full + fullLen, sb->segData[k], sb->segLen[k]);
                        fullLen += sb->segLen[k];
                    }
                }
                sb->used = false;
                handleTsdu(full, fullLen, nowMs);
            }
        }
    }
}

/* =========================================================================
 * Physical channel frame handler (SCR detection + Voice/Data dispatch)
 * ========================================================================= */

static void detectScr(const uint8_t frData[TP_DATA_LEN])
{
    for (int s = 0; s < 128; ++s) {
        tpFrame_t fr;
        decodePhyFrame(&fr, frData, tp.isUhf, s);
        if (fr.broken != 0) {
            if (tp.scrStat[s] >= 2)
                tp.scrStat[s] -= 2;
            else
                tp.scrStat[s] = 0;
        } else {
            if (tp.scrStat[s] < 1000)
                tp.scrStat[s]++;
        }
    }

    int best = 0, second = 1;
    if (tp.scrStat[1] > tp.scrStat[0]) {
        best = 1;
        second = 0;
    }
    for (int s = 2; s < 128; ++s) {
        if (tp.scrStat[s] >= tp.scrStat[best]) {
            second = best;
            best = s;
        } else if (tp.scrStat[s] > tp.scrStat[second]) {
            second = s;
        }
    }
    tp.scrGuess = best;
    /* Fast lock once one SCR leads cleanly by 6 valid frames (~120-200 ms) */
    if (tp.scrStat[best] - tp.scrStat[second] >= 6) {
        tp.scr = best;
        tp.status.scr = (int8_t)best;
    }
}

static void processPhyFrame(const uint8_t frData[TP_DATA_LEN], uint32_t nowMs)
{
    if (tp.scr < 0)
        detectScr(frData);

    int useScr = (tp.scr >= 0) ? tp.scr : tp.scrGuess;
    tpFrame_t fr;
    decodePhyFrame(&fr, frData, tp.isUhf, useScr);

    if (fr.broken != 0) {
        tp.status.badFrames++;
        /* Packet Loss Concealment: smoothly bridge 1..4 broken voice frames
         * instead of injecting harsh silence dropouts mid-word! */
        if (tp.status.voiceActive && !tp.status.encrypted && tp.voiceLostRun < 4u) {
            tp.voiceLostRun++;
            static int16_t pcm[TETRAPOL_FRAME_SAMPLES];
            tetrapol_rpcelpConceal(&tp.rpcelp, pcm, tp.voiceLostRun);
            tetrapolAudioCb_t cb = tpAudioCb;
            if (cb != NULL) {
                TETRAPOL_UNLOCK();
                cb(pcm);
                TETRAPOL_LOCK();
            }
        }
        /* Only re-detect SCR if NOT locked via CCH grant and NOT in active speech */
        if (tp.scr >= 0 && !tp.forcedScrMode && !tp.status.voiceActive &&
            tp.status.badFrames > 40u && (tp.status.badFrames % 40u) == 0u) {
            tp.scr = -1;
            tp.status.scr = -1;
            memset(tp.scrStat, 0, sizeof(tp.scrStat));
        }
        return;
    }

    tp.status.goodFrames++;
    tp.status.scr = (int8_t)useScr;

    if (fr.frType == TP_FT_VOICE) {
        tp.status.voiceFrames++;
        tp.voiceLostRun = 0u;
        tp.endConfirm   = 0u;
        tp.lastVoiceFrameMs = nowMs;
        tp.status.lastVoiceMs = nowMs;
        tp.status.lastActivityMs = nowMs;

        /* Do NOT synthesize audio when encrypted & skipEnc is enabled */
        if (tp.status.encrypted && tp.status.skipEnc) {
            tp.status.voiceActive = false;
            return;
        }

        tp.status.voiceActive = true;

        /* Unpack exact 120 voice bits: voice1[0..19] + voice2[0..99] */
        uint8_t vbits[120];
        memcpy(vbits, fr.bits + 1, 20);
        memcpy(vbits + 20, fr.bits + 26, 100);

        static int16_t pcm[TETRAPOL_FRAME_SAMPLES];
        tetrapol_rpcelpDecode(&tp.rpcelp, vbits, pcm);

        tetrapolAudioCb_t cb = tpAudioCb;
        if (cb != NULL) {
            TETRAPOL_UNLOCK();
            cb(pcm);
            TETRAPOL_LOCK();
        }
        return;
    }

    /* Data frame: ASB bit0 routes to VCH (in-band voice ctrl) vs main CCH/SCH */
    uint8_t asb0 = fr.bits[1 + 66];
    tpDataFrame_t *df = asb0 ? &tp.dfVch : &tp.dfMain;
    int r = dfPushFrame(df, &fr);
    if (r > 0) {
        uint8_t hdlcRaw[8 * TP_MAX_MB_BLOCKS];
        int nbits = dfGetBytes(df, hdlcRaw);
        handleHdlcBytes(hdlcRaw, nbits, nowMs);
    }
}

/* =========================================================================
 * Sync word search & tracking (normal + inverted polarity auto-detect)
 * ========================================================================= */

static int cmpSync(const uint8_t *d, bool inv)
{
    static const uint8_t dsync[7] = { 1, 0, 1, 0, 0, 1, 1 };
    int err = 0;
    uint8_t mask = inv ? 1u : 0u;
    for (int i = 0; i < 7; ++i)
        err += (dsync[i] ^ mask) ^ d[i + 1];
    return err;
}

static bool findSync(void)
{
    int end = tp.bitEnd - TP_FRAME_LEN - TP_HDR_LEN;
    while (tp.bitBegin <= end) {
        int eNorm = cmpSync(&tp.bitBuf[tp.bitBegin], false) +
                    cmpSync(&tp.bitBuf[tp.bitBegin + TP_FRAME_LEN], false);
        if (eNorm <= 1) {
            tp.inverted = false;
            tp.syncErrs = 0;
            return true;
        }
        int eInv = cmpSync(&tp.bitBuf[tp.bitBegin], true) +
                   cmpSync(&tp.bitBuf[tp.bitBegin + TP_FRAME_LEN], true);
        if (eInv <= 1) {
            tp.inverted = true;
            tp.syncErrs = 0;
            return true;
        }
        tp.bitBegin++;
    }
    return false;
}

static void extractDiffFrame(uint8_t out152[TP_DATA_LEN])
{
    const uint8_t *src = &tp.bitBuf[tp.bitBegin + TP_HDR_LEN];
    uint8_t inv = tp.inverted ? 1u : 0u;
    uint8_t prev = 0u;
    for (int i = 0; i < TP_DATA_LEN; ++i) {
        uint8_t b = (src[i] ^ inv) & 1u;
        prev = b ^ prev;
        out152[i] = prev;
    }
    tp.bitBegin += TP_FRAME_LEN;
}

static int nextFrame(uint8_t out152[TP_DATA_LEN])
{
    if (tp.bitEnd - tp.bitBegin < TP_FRAME_LEN)
        return 0;

    /* Stay locked with <= 1 bit error in the 7-bit sync word (prevents fading drops) */
    int curErr = cmpSync(&tp.bitBuf[tp.bitBegin], tp.inverted);
    if (curErr <= 1) {
        extractDiffFrame(out152);
        if (curErr == 0 && tp.syncErrs > 0)
            tp.syncErrs--;
        return 1;
    }

    if (tp.syncErrs > 15)
        return -1;

    /* Slip recovery within +/-8 bits */
    int maxSlip = 8;
    int bestPos = -1;
    int bestErr = 99;
    int maxEnd  = tp.bitEnd - TP_FRAME_LEN - TP_HDR_LEN;

    for (int off = 0; off <= maxSlip; ++off) {
        int p1 = tp.bitBegin + off;
        if (p1 <= maxEnd) {
            int e = cmpSync(&tp.bitBuf[p1], tp.inverted) +
                    cmpSync(&tp.bitBuf[p1 + TP_FRAME_LEN], tp.inverted);
            if (e < bestErr) {
                bestErr = e;
                bestPos = p1;
            }
        }
        if (off > 0) {
            int p2 = tp.bitBegin - off;
            if (p2 >= 0 && p2 <= maxEnd) {
                int e = cmpSync(&tp.bitBuf[p2], tp.inverted) +
                        cmpSync(&tp.bitBuf[p2 + TP_FRAME_LEN], tp.inverted);
                if (e < bestErr) {
                    bestErr = e;
                    bestPos = p2;
                }
            }
        }
        if (bestErr == 0)
            break;
    }

    if (bestPos < 0 || bestErr > 2) {
        tp.syncErrs += 1;
        if (tp.syncErrs > 15)
            return -1;
        /* Keep nominal position across short fade */
        extractDiffFrame(out152);
        return 1;
    }

    if (bestErr > 1)
        tp.syncErrs += 1;
    else if (tp.syncErrs > 0)
        tp.syncErrs--;
    tp.bitBegin = bestPos;
    extractDiffFrame(out152);
    return 1;
}

static void feedBits(const uint8_t *bits, int nbits, uint32_t nowMs)
{
    /* Compact bit buffer before appending */
    int keepBefore = (tp.bitBegin > TP_DATA_OFFS) ? TP_DATA_OFFS : tp.bitBegin;
    int avail = tp.bitEnd - tp.bitBegin;
    if (tp.bitBegin > TP_DATA_OFFS) {
        memmove(tp.bitBuf, &tp.bitBuf[tp.bitBegin - keepBefore],
                (size_t)(avail + keepBefore));
        tp.bitBegin = keepBefore;
        tp.bitEnd   = keepBefore + avail;
    }

    int space = TP_RING_LEN - tp.bitEnd;
    if (nbits > space)
        nbits = space;
    if (nbits > 0) {
        memcpy(&tp.bitBuf[tp.bitEnd], bits, (size_t)nbits);
        tp.bitEnd += nbits;
    }

    if (!tp.hasSync) {
        tp.hasSync = findSync();
        if (!tp.hasSync)
            return;
        tp.status.synced   = true;
        tp.status.inverted = tp.inverted;
        dfReset(&tp.dfMain);
        dfReset(&tp.dfVch);
    }

    uint8_t frData[TP_DATA_LEN];
    int r;
    while ((r = nextFrame(frData)) > 0) {
        processPhyFrame(frData, nowMs);
        tp.status.syncErrs = (uint8_t)tp.syncErrs;
    }

    if (r < 0) {
        tp.hasSync        = false;
        tp.status.synced  = false;
        tp.status.voiceActive = false;
        dfReset(&tp.dfMain);
        dfReset(&tp.dfVch);
    }
}

/* =========================================================================
 * Public API
 * ========================================================================= */

void tetrapol_init(void)
{
    TETRAPOL_LOCK();
    memset(&tp, 0, sizeof(tp));
    tp.spbQ12          = TETRAPOL_SPB_Q12;
    tp.scr             = -1;
    tp.status.scr      = -1;
    tp.status.followEn = true;
    tp.status.skipEnc  = true;
    tp.status.bandPlan = TETRAPOL_PLAN_INPT_10K;
    tetrapol_rpcelpReset(&tp.rpcelp);
    tpInited           = true;
    TETRAPOL_UNLOCK();
}

void tetrapol_reset(uint32_t homeFreqHz)
{
    if (!tpInited)
        tetrapol_init();
    TETRAPOL_LOCK();
    bool followEn  = tp.status.followEn;
    bool skipEnc   = tp.status.skipEnc;
    uint8_t plan   = tp.status.bandPlan;
    uint8_t hHead  = tp.histHead;
    uint8_t hCnt   = tp.histCount;

    tp.lpfPos      = 0;
    memset(tp.lpfHist, 0, sizeof(tp.lpfHist));
    tp.dcEstQ4     = 0;
    tp.envMaxQ4    = 0;
    tp.envMinQ4    = 0;
    tp.prevFiltQ4  = 0;
    tp.bitPhaseQ12 = 0;
    tp.spbQ12      = TETRAPOL_SPB_Q12;
    tp.prevSign    = false;
    tp.bitBegin    = TP_DATA_OFFS;
    tp.bitEnd      = TP_DATA_OFFS;
    tp.hasSync     = false;
    tp.inverted    = false;
    tp.syncErrs    = 0;
    tp.isUhf       = (homeFreqHz >= 300000000u);
    tp.scr         = -1;
    tp.scrGuess    = 0;
    tp.forcedScrMode = false;
    tp.voiceLostRun  = 0u;
    tp.endConfirm    = 0u;
    memset(tp.scrStat, 0, sizeof(tp.scrStat));
    dfReset(&tp.dfMain);
    dfReset(&tp.dfVch);
    memset(tp.segBuf, 0, sizeof(tp.segBuf));
    tetrapol_rpcelpReset(&tp.rpcelp);
    tp.isFollowTch = false;
    memset(&tp.followReq, 0, sizeof(tp.followReq));

    memset(&tp.status, 0, sizeof(tp.status));
    tp.status.scr          = -1;
    tp.status.followEn     = followEn;
    tp.status.skipEnc      = skipEnc;
    tp.status.bandPlan     = plan;
    tp.status.homeFreqHz   = homeFreqHz;
    tp.status.activeFreqHz = homeFreqHz;
    tp.status.historyCount = hCnt;
    tp.histHead            = hHead;
    tp.histCount           = hCnt;
    TETRAPOL_UNLOCK();
}

void tetrapol_retuneReset(uint32_t tunedFreqHz, int forcedScr, bool isFollowTch)
{
    TETRAPOL_LOCK();
    tp.lpfPos      = 0;
    memset(tp.lpfHist, 0, sizeof(tp.lpfHist));
    tp.dcEstQ4     = 0;
    tp.envMaxQ4    = 0;
    tp.envMinQ4    = 0;
    tp.prevFiltQ4  = 0;
    tp.bitPhaseQ12 = 0;
    tp.spbQ12      = TETRAPOL_SPB_Q12;
    tp.bitBegin    = TP_DATA_OFFS;
    tp.bitEnd      = TP_DATA_OFFS;
    tp.hasSync     = false;
    tp.syncErrs    = 0;
    tp.isUhf       = (tunedFreqHz >= 300000000u);
    tp.voiceLostRun = 0u;
    tp.endConfirm   = 0u;
    memset(tp.scrStat, 0, sizeof(tp.scrStat));
    if (forcedScr >= 0 && forcedScr < 128) {
        tp.scr           = forcedScr;
        tp.scrGuess      = forcedScr;
        tp.forcedScrMode = true;
        tp.status.scr    = (int8_t)forcedScr;
    } else {
        tp.scr           = -1;
        tp.scrGuess      = 0;
        tp.forcedScrMode = false;
        tp.status.scr    = -1;
    }
    dfReset(&tp.dfMain);
    dfReset(&tp.dfVch);
    memset(tp.segBuf, 0, sizeof(tp.segBuf));
    tetrapol_rpcelpReset(&tp.rpcelp);

    tp.isFollowTch         = isFollowTch;
    tp.status.following    = isFollowTch;
    tp.status.synced       = false;
    tp.status.voiceActive  = false;
    tp.status.activeFreqHz = tunedFreqHz;
    if (isFollowTch) {
        tp.status.encrypted = false;
        tp.followStartMs    = 0u;
        tp.lastVoiceFrameMs = 0u;
    }
    memset(&tp.followReq, 0, sizeof(tp.followReq));
    TETRAPOL_UNLOCK();
}

void tetrapol_onReturnHome(uint32_t homeFreqHz)
{
    tetrapol_retuneReset(homeFreqHz, -1, false);
}

void tetrapol_setAudioCallback(tetrapolAudioCb_t cb)
{
    tpAudioCb = cb;
}

void tetrapol_processSamples(const int16_t *samples, size_t len, uint32_t nowMs)
{
    if (samples == NULL || len == 0u)
        return;

    TETRAPOL_LOCK();

    if (tp.isFollowTch && tp.followStartMs == 0u)
        tp.followStartMs = nowMs;

    uint8_t outBits[256];
    int nBits = 0;

    for (size_t i = 0u; i < len; ++i) {
        /* 7-tap Gaussian/Blackman smoothing LPF at 48 kHz (integer Q15 -> Q4) */
        tp.lpfHist[tp.lpfPos] = samples[i];
        int32_t acc = 0;
        uint8_t idx = tp.lpfPos;
        for (int k = 0; k < 7; ++k) {
            acc += (int32_t)tp.lpfHist[idx] * (int32_t)gmskLpfQ15[k];
            idx = (idx == 0u) ? 6u : (uint8_t)(idx - 1u);
        }
        tp.lpfPos = (uint8_t)((tp.lpfPos + 1u) % 7u);
        int32_t yQ4 = acc >> 11; /* (acc >> 15) << 4 */

        /* Min/max envelope DC tracker in Q4: stays centered across long GMSK runs */
        if (yQ4 > tp.envMaxQ4) tp.envMaxQ4 = yQ4;
        else                  tp.envMaxQ4 -= (tp.envMaxQ4 - yQ4) >> 9;
        if (yQ4 < tp.envMinQ4) tp.envMinQ4 = yQ4;
        else                  tp.envMinQ4 += (yQ4 - tp.envMinQ4) >> 9;
        int32_t midQ4 = (tp.envMaxQ4 + tp.envMinQ4) >> 1;
        tp.dcEstQ4 += ((midQ4 - tp.dcEstQ4) * 5) >> 8; /* ~0.0195 */
        int32_t sQ4 = yQ4 - tp.dcEstQ4;
        int32_t spanQ4 = tp.envMaxQ4 - tp.envMinQ4;

        /* Smooth zero-crossing timing PLL in Q12 */
        bool sign = (sQ4 >= 0);
        if (sign != tp.prevSign) {
            int32_t diffQ4 = sQ4 - tp.prevFiltQ4;
            if (diffQ4 < 0) diffQ4 = -diffQ4;
            if (diffQ4 > ((spanQ4 * 20) >> 8)) { /* ~0.078 * span */
                int32_t errQ12 = (tp.spbQ12 >> 1) - tp.bitPhaseQ12;
                tp.bitPhaseQ12 += (errQ12 * 287) >> 12; /* ~0.07 */
            }
            tp.prevSign = sign;
        }

        tp.bitPhaseQ12 += 4096; /* +1.0 sample */
        if (tp.bitPhaseQ12 >= tp.spbQ12) {
            tp.bitPhaseQ12 -= tp.spbQ12;
            outBits[nBits++] = (sQ4 >= 0) ? 1u : 0u;
            if (nBits == (int)sizeof(outBits)) {
                feedBits(outBits, nBits, nowMs);
                nBits = 0;
            }
        }
        tp.prevFiltQ4 = sQ4;
    }

    if (nBits > 0)
        feedBits(outBits, nBits, nowMs);

    /* Voice activity hang timer */
    if (tp.status.voiceActive && (nowMs - tp.lastVoiceFrameMs) > VOICE_ACTIVE_HANG_MS)
        tp.status.voiceActive = false;

    /* Clear live caller / vehicle identity 10s after last activity/speech */
    if (tp.status.voiceActive &&
        (tp.status.lastCaller[0] != '\0' || tp.status.activeTti != 0u))
        tp.lastCallerMs = nowMs;
    if (!tp.status.voiceActive &&
        (tp.status.lastCaller[0] != '\0' || tp.status.activeTti != 0u) &&
        (nowMs - tp.lastCallerMs) >= CALLER_HOLD_MS) {
        tp.status.lastCaller[0] = '\0';
        tp.status.activeTti     = 0u;
    }

    /* CCH -> TCH follow return-home watchdog */
    if (tp.isFollowTch) {
        if (tp.lastVoiceFrameMs == 0u) {
            if ((nowMs - tp.followStartMs) > FOLLOW_NO_VOICE_MS) {
                tp.followReq.active     = false;
                tp.followReq.returnHome = true;
            }
        } else if ((nowMs - tp.lastVoiceFrameMs) > FOLLOW_VOICE_HANG_MS) {
            tp.followReq.active     = false;
            tp.followReq.returnHome = true;
        }
    }

    TETRAPOL_UNLOCK();
}

bool tetrapol_takeFollowReq(tetrapolFollowReq_t *req)
{
    if (req == NULL)
        return false;
    bool has = false;
    TETRAPOL_LOCK();
    if (tp.followReq.active || tp.followReq.returnHome) {
        *req = tp.followReq;
        memset(&tp.followReq, 0, sizeof(tp.followReq));
        has = true;
    }
    TETRAPOL_UNLOCK();
    return has;
}

void tetrapol_setFollow(bool en)
{
    TETRAPOL_LOCK();
    tp.status.followEn = en;
    if (!en && tp.isFollowTch) {
        tp.followReq.active     = false;
        tp.followReq.returnHome = true;
    }
    TETRAPOL_UNLOCK();
}

void tetrapol_setSkipEnc(bool en)
{
    TETRAPOL_LOCK();
    tp.status.skipEnc = en;
    TETRAPOL_UNLOCK();
}

void tetrapol_setBandPlan(uint8_t plan)
{
    if (plan >= TETRAPOL_PLAN_COUNT)
        plan = TETRAPOL_PLAN_INPT_10K;
    TETRAPOL_LOCK();
    tp.status.bandPlan = plan;
    TETRAPOL_UNLOCK();
}

uint8_t tetrapol_cycleBandPlan(void)
{
    TETRAPOL_LOCK();
    tp.status.bandPlan = (uint8_t)((tp.status.bandPlan + 1u) % TETRAPOL_PLAN_COUNT);
    uint8_t p = tp.status.bandPlan;
    TETRAPOL_UNLOCK();
    return p;
}

void tetrapol_skipCurrentCall(void)
{
    TETRAPOL_LOCK();
    if (tp.isFollowTch) {
        tp.skipGroupId      = tp.status.activeGroup;
        tp.skipChanId       = tp.status.activeChannel;
        tp.lastFollowSkipMs = tp.status.lastActivityMs;
        tp.followReq.active     = false;
        tp.followReq.returnHome = true;
    }
    TETRAPOL_UNLOCK();
}

void tetrapol_clearHistory(void)
{
    TETRAPOL_LOCK();
    tp.histHead  = 0u;
    tp.histCount = 0u;
    tp.status.historyCount = 0u;
    tp.status.nNeighbours  = 0u;
    TETRAPOL_UNLOCK();
}

void tetrapol_getStatus(tetrapolStatus_t *out)
{
    if (out == NULL)
        return;
    TETRAPOL_LOCK();
    *out = tp.status;
    TETRAPOL_UNLOCK();
}

bool tetrapol_getHistory(uint8_t index, tetrapolEvent_t *out)
{
    if (out == NULL)
        return false;
    bool ok = false;
    TETRAPOL_LOCK();
    if (index < tp.histCount) {
        uint8_t pos = (uint8_t)((tp.histHead + index) % TETRAPOL_HISTORY_SIZE);
        *out = tp.history[pos];
        ok = true;
    }
    TETRAPOL_UNLOCK();
    return ok;
}

/* =========================================================================
 * France INPT / ANTARES RFSI lookup tables (RRR-F-SS-III -> clear labels)
 * Stored in const Flash (zero RAM footprint), pure 7-bit ASCII for C62 fonts.
 * ========================================================================= */

static const char *const kInptDepts[96] = {
    "",               "Ain",            "Aisne",          "Allier",
    "Alpes Hte-Prov", "Hautes-Alpes",   "Alpes-Marit.",   "Ardeche",
    "Ardennes",       "Ariege",         "Aube",           "Aude",
    "Aveyron",        "B-du-Rhone",     "Calvados",       "Cantal",
    "Charente",       "Charente-Mar.",  "Cher",           "Correze",
    "Corse",          "Cote-d'Or",      "Cotes-d'Armor",  "Creuse",
    "Dordogne",       "Doubs",          "Drome",          "Eure",
    "Eure-et-Loir",   "Finistere",      "Gard",           "Hte-Garonne",
    "Gers",           "Gironde",        "Herault",        "Ille-et-Vil.",
    "Indre",          "Indre-et-Loire", "Isere",          "Jura",
    "Landes",         "Loir-et-Cher",   "Loire",          "Haute-Loire",
    "Loire-Atlant.",  "Loiret",         "Lot",            "Lot-et-Gar.",
    "Lozere",         "Maine-et-Loire", "Manche",         "Marne",
    "Haute-Marne",    "Mayenne",        "Meurthe-Mos.",   "Meuse",
    "Morbihan",       "Moselle",        "Nievre",         "Nord",
    "Oise",           "Orne",           "Pas-de-Calais",  "Puy-de-Dome",
    "Pyr-Atlant.",    "Htes-Pyrenees",  "Pyr-Orient.",    "Bas-Rhin",
    "Haut-Rhin",      "Rhone",          "Haute-Saone",    "Saone-et-Loire",
    "Sarthe",         "Savoie",         "Haute-Savoie",   "Paris",
    "Seine-Marit.",   "Seine-et-Marne", "Yvelines",       "Deux-Sevres",
    "Somme",          "Tarn",           "Tarn-et-Gar.",   "Var",
    "Vaucluse",       "Vendee",         "Vienne",         "Haute-Vienne",
    "Vosges",         "Yonne",          "T. de Belfort",  "Essonne",
    "Hts-de-Seine",   "Seine-St-Denis", "Val-de-Marne",   "Val-d'Oise"
};

static const char *const kInptFleets[10] = {
    "Special",      "Defense",      "ANTARES",      "Securite pub",
    "DOPC",         "PAF",          "CRS",          "DRPP",
    "DCPJ",         "CORAIL NG"
};

static const char *lookupAntaresVehicle(uint8_t ss)
{
    switch (ss) {
        case 13: return "Cmdt SAMU/PC";
        case 14: return "Logist. SAMU";
        case 15: return "SAMU/SMUR";
        case 16: return "SAMU Autorite";
        case 17: return "BMPM/COSSIM";
        case 18: return "CODIS/COGIC";
        case 19: return "Avion/Helico";
        case 20: return "VSAB/VSAV";
        case 21: return "VAMUR/AR";
        case 22: return "VLM";
        case 23: return "CYNO";
        case 24: return "VSRL";
        case 25: return "VSRM";
        case 26: return "VSRS";
        case 27: return "VIMP/GRIMP";
        case 30: return "VPI";
        case 31: return "FPTL";
        case 32: return "FPT";
        case 33: return "FPTSR";
        case 34: return "CCRM";
        case 35: return "CCRS";
        case 36: return "FMOGP";
        case 37: return "FPD/CD";
        case 38: return "FTEX";
        case 39: return "FLTEX";
        case 40: return "FMTEX";
        case 41: return "VPO";
        case 42: return "CDHR";
        case 50: return "CCFL";
        case 51: return "CCFM";
        case 52: return "CCFS";
        case 53: return "UFR";
        case 54: return "Gr. Ravit.";
        case 60: return "EP 18";
        case 61: return "EP 24";
        case 62: return "EP 30";
        case 63: return "Autre echelle";
        case 64: return "CBEA";
        case 70: return "Camion Grue";
        case 71: return "VCH";
        case 72: return "VR";
        case 73: return "VSD";
        case 74: return "VAR";
        case 75: return "FEV";
        case 76: return "VAT";
        case 77: return "VPCE";
        case 78: return "VPL";
        case 79: return "Bateau";
        case 81: return "VL Off.Rens";
        case 82: return "VLHR Ch.Col";
        case 83: return "VTP";
        case 84: return "VTU";
        case 88: return "CDT BMPM";
        case 89: return "CDT SIS";
        case 90: return "Fixe";
        case 91: return "SAIP";
        case 92: return "Port. SAMU";
        case 93:
        case 94:
        case 95: return "Portatif";
        case 96: return "Aut. TKG210";
        case 97: return "Repeteur fixe";
        case 98: return "Maintenance";
        case 99: return "Occasionnel";
        default: return NULL;
    }
}

static bool isAsciiDigit(char c)
{
    return (c >= '0' && c <= '9');
}

bool tetrapol_decodeRfsi(const char *caller, tetrapolRfsiInfo_t *out)
{
    if (out == NULL)
        return false;
    memset(out, 0, sizeof(*out));
    if (caller == NULL || strlen(caller) < 12u)
        return false;
    if (caller[3] != '-' || caller[5] != '-' || caller[8] != '-')
        return false;
    if (!isAsciiDigit(caller[0]) || !isAsciiDigit(caller[1]) ||
        !isAsciiDigit(caller[2]) || !isAsciiDigit(caller[4]) ||
        !isAsciiDigit(caller[6]) || !isAsciiDigit(caller[7]) ||
        !isAsciiDigit(caller[9]) || !isAsciiDigit(caller[10]) ||
        !isAsciiDigit(caller[11]))
        return false;

    uint16_t rrr = (uint16_t)((caller[0] - '0') * 100 +
                              (caller[1] - '0') * 10 +
                              (caller[2] - '0'));
    uint8_t  f   = (uint8_t)(caller[4] - '0');
    uint8_t  ss  = (uint8_t)((caller[6] - '0') * 10 + (caller[7] - '0'));

    out->valid   = true;
    out->rrr     = rrr;
    out->fleetId = f;
    out->ss      = ss;
    out->unit[0] = caller[9];
    out->unit[1] = caller[10];
    out->unit[2] = caller[11];
    out->unit[3] = '\0';

    /* Department lookup */
    if (rrr == 0u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "00");
        snprintf(out->dept, sizeof(out->dept), "Interdept.");
    } else if (rrr == 2u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "NAT");
        snprintf(out->dept, sizeof(out->dept), "Nat. ANTARES");
    } else if (rrr == 9u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "00");
        snprintf(out->dept, sizeof(out->dept), "CORG");
    } else if (rrr == 201u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "2A");
        snprintf(out->dept, sizeof(out->dept), "2A Corse Sud");
    } else if (rrr == 202u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "2B");
        snprintf(out->dept, sizeof(out->dept), "2B Hte-Corse");
    } else if (rrr == 971u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "971");
        snprintf(out->dept, sizeof(out->dept), "971 Guadeloupe");
    } else if (rrr == 972u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "972");
        snprintf(out->dept, sizeof(out->dept), "972 Martinique");
    } else if (rrr == 973u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "973");
        snprintf(out->dept, sizeof(out->dept), "973 Guyane");
    } else if (rrr == 974u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "974");
        snprintf(out->dept, sizeof(out->dept), "974 Reunion");
    } else if (rrr == 976u) {
        snprintf(out->deptCode, sizeof(out->deptCode), "976");
        snprintf(out->dept, sizeof(out->dept), "976 Mayotte");
    } else if (rrr >= 10u && rrr <= 950u && (rrr % 10u) == 0u && rrr != 200u) {
        uint8_t d = (uint8_t)(rrr / 10u);
        snprintf(out->deptCode, sizeof(out->deptCode), "%02u", (unsigned)d);
        snprintf(out->dept, sizeof(out->dept), "%02u %s",
                 (unsigned)d, kInptDepts[d]);
    } else {
        snprintf(out->deptCode, sizeof(out->deptCode), "%03u", (unsigned)rrr);
        snprintf(out->dept, sizeof(out->dept), "Dept %03u", (unsigned)rrr);
    }

    /* Fleet lookup */
    snprintf(out->fleet, sizeof(out->fleet), "%s",
             (f < 10u) ? kInptFleets[f] : "Flotte ?");

    /* Vehicle / subgroup lookup */
    const char *veh = lookupAntaresVehicle(ss);
    if (veh != NULL)
        snprintf(out->vehicle, sizeof(out->vehicle), "%s", veh);
    else
        snprintf(out->vehicle, sizeof(out->vehicle), "S/gr %02u", (unsigned)ss);

    return true;
}



void tetrapol_feedRawBits(const uint8_t *bits, int nbits, uint32_t nowMs)
{
    if (bits == NULL || nbits <= 0)
        return;
    TETRAPOL_LOCK();
    if (tp.isFollowTch && tp.followStartMs == 0u)
        tp.followStartMs = nowMs;
    feedBits(bits, nbits, nowMs);
    TETRAPOL_UNLOCK();
}
