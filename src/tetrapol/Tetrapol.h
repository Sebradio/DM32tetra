/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef OPENRTX_TETRAPOL_H
#define OPENRTX_TETRAPOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TETRAPOL_SAMPLE_RATE      32000u
#define TETRAPOL_AUDIO_RATE       8000u
#define TETRAPOL_FRAME_SAMPLES    160u  /* 20 ms at 8 kHz */
#define TETRAPOL_HISTORY_SIZE     24u
#define TETRAPOL_MAX_NEIGHBOURS   12u

/* Frequency raster plans for CCH -> TCH channel_id conversion */
enum tetrapolBandPlan {
    TETRAPOL_PLAN_INPT_10K = 0, /* France INPT 380-400 MHz: 368.645 MHz + ch * 10 kHz */
    TETRAPOL_PLAN_UHF_12K5 = 1, /* UHF 12.5 kHz: 368.640 MHz + ch * 12.5 kHz */
    TETRAPOL_PLAN_400_12K5 = 2, /* UHF 400 MHz 12.5 kHz: 400.000 MHz + ch * 12.5 kHz */
    TETRAPOL_PLAN_COUNT    = 3
};

enum tetrapolEvtKind {
    TETRAPOL_EVT_NONE       = 0,
    TETRAPOL_EVT_GRP_ACT    = 1, /* D_GROUP_ACTIVATION */
    TETRAPOL_EVT_CALL_CONN  = 2, /* D_CALL_CONNECT */
    TETRAPOL_EVT_PAGING     = 3, /* D_GROUP_PAGING */
    TETRAPOL_EVT_SYS_INFO   = 4, /* D_SYSTEM_INFO */
    TETRAPOL_EVT_VOICE      = 5, /* Direct TCH clear voice */
    TETRAPOL_EVT_END        = 6  /* D_GROUP_END / D_GROUP_IDLE / D_RELEASE */
};

typedef struct {
    uint8_t  kind;      /* enum tetrapolEvtKind */
    bool     encrypted;
    uint16_t groupId;
    uint16_t channelId;
    uint32_t freqHz;
    uint8_t  bsId;
    uint8_t  rswId;
    uint8_t  scr;
    uint32_t tickMs;
    char     caller[16]; /* RFSI (RRR-F-SS-III) or TTI if known */
} tetrapolEvent_t;

typedef struct {
    uint16_t channelId;
    uint32_t freqHz;
    uint8_t  bnNb;
} tetrapolNeighbour_t;

typedef struct {
    bool     synced;
    bool     inverted;
    bool     isCch;        /* Received D_SYSTEM_INFO on home carrier */
    bool     following;    /* Currently retuned away from CCH to a TCH */
    bool     voiceActive;  /* Decoding clear RP-CELP voice frames now */
    bool     encrypted;    /* Active/last call is encrypted (audio muted) */
    bool     followEn;     /* User setting: CCH -> TCH auto follow */
    bool     skipEnc;      /* User setting: skip/mute encrypted calls */
    uint8_t  bandPlan;     /* enum tetrapolBandPlan */
    int8_t   scr;          /* Detected/active scrambling code 0..127, -1=searching */
    uint8_t  syncErrs;
    uint8_t  countryCode;
    uint8_t  netId;
    uint8_t  bnId;
    uint8_t  bsId;
    uint8_t  rswId;
    uint8_t  cellMode;
    uint16_t cellBn;
    uint16_t activeGroup;
    uint16_t activeChannel;
    uint16_t activeTti;
    uint32_t homeFreqHz;
    uint32_t activeFreqHz;
    uint32_t goodFrames;
    uint32_t badFrames;
    uint32_t voiceFrames;
    uint32_t tsduCount;
    uint32_t encSkipped;
    uint32_t lastVoiceMs;
    uint32_t lastActivityMs;
    uint8_t  nNeighbours;
    tetrapolNeighbour_t neighbours[TETRAPOL_MAX_NEIGHBOURS];
    uint8_t  historyCount;
    char     lastCaller[16]; /* Active/last caller RFSI (RRR-F-SS-III) or TTI */
    char     lastInfo[36];
} tetrapolStatus_t;

/* Pending CCH -> TCH follow target reported to OpMode_TETRAPOL */
typedef struct {
    bool     active;
    bool     returnHome;
    uint32_t targetFreqHz;
    uint16_t channelId;
    uint16_t groupId;
    uint8_t  scr;
    bool     hasScr;
} tetrapolFollowReq_t;

/* Callback invoked when a clear 20 ms RP-CELP speech frame (160 samples @ 8 kHz) is ready */
typedef void (*tetrapolAudioCb_t)(const int16_t pcm[TETRAPOL_FRAME_SAMPLES]);

void tetrapol_init(void);
void tetrapol_reset(uint32_t homeFreqHz);
void tetrapol_retuneReset(uint32_t tunedFreqHz, int forcedScr, bool isFollowTch);
void tetrapol_setAudioCallback(tetrapolAudioCb_t cb);
void tetrapol_processSamples(const int16_t *samples, size_t len, uint32_t nowMs);

/* Consume any pending CCH <-> TCH retune request */
bool tetrapol_takeFollowReq(tetrapolFollowReq_t *req);
/* Notify decoder that we returned to CCH home frequency */
void tetrapol_onReturnHome(uint32_t homeFreqHz);

/* Runtime controls (UI & settings) */
void    tetrapol_setFollow(bool en);
void    tetrapol_setSkipEnc(bool en);
void    tetrapol_setBandPlan(uint8_t plan);
uint8_t tetrapol_cycleBandPlan(void);
void    tetrapol_skipCurrentCall(void);
void    tetrapol_clearHistory(void);

/* Convert channel_id <-> Hz using current band plan */
uint32_t tetrapol_channelToFreq(uint16_t channelId, uint8_t plan);
uint16_t tetrapol_freqToChannel(uint32_t freqHz, uint8_t plan);

/* Thread-safe status & event history access */
void tetrapol_getStatus(tetrapolStatus_t *out);
bool tetrapol_getHistory(uint8_t index, tetrapolEvent_t *out);

/* Human-readable INPT/ANTARES RFSI lookup (RRR-F-SS-III -> dept, fleet, vehicle) */
typedef struct {
    bool     valid;
    uint16_t rrr;
    uint8_t  fleetId;
    uint8_t  ss;
    char     deptCode[4];  /* e.g. "34", "2A", "75", "00" */
    char     dept[18];     /* e.g. "34 Herault", "75 Paris" */
    char     fleet[16];    /* e.g. "ANTARES", "CRS", "Securite pub" */
    char     vehicle[22];  /* e.g. "VSAB/VSAV", "FPTSR", "SAMU/SMUR" */
    char     unit[4];      /* e.g. "014" */
} tetrapolRfsiInfo_t;

bool tetrapol_decodeRfsi(const char *caller, tetrapolRfsiInfo_t *out);

/* RP-CELP 6 kbps voice decoder (native C float, Cortex-M33 FPU) */
typedef struct {
    float tab[160 * 3];
    float tab2[160 * 3];
    float oldLar[10];
    float stV[11];
    float agcPeaks[25];
    uint8_t agcPos;
    float agcGain;
    int16_t lastPcm[TETRAPOL_FRAME_SAMPLES];
} tetrapolRpcelp_t;

void tetrapol_rpcelpReset(tetrapolRpcelp_t *st);
void tetrapol_rpcelpDecode(tetrapolRpcelp_t *st,
                           const uint8_t voiceBits[120],
                           int16_t pcmOut[TETRAPOL_FRAME_SAMPLES]);
void tetrapol_rpcelpConceal(tetrapolRpcelp_t *st,
                            int16_t pcmOut[TETRAPOL_FRAME_SAMPLES],
                            uint8_t lostRun);

#ifdef __cplusplus
}
#endif

#endif /* OPENRTX_TETRAPOL_H */
