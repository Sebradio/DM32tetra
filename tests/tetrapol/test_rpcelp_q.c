#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tetrapol_rpcelp_q.h"

/* Minimal declarations matching Retevis-C62-Ultra62 Tetrapol.h for reference */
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

extern void tetrapol_rpcelpReset(tetrapolRpcelp_t *st);
extern void tetrapol_rpcelpDecode(tetrapolRpcelp_t *st,
                                  const uint8_t voiceBits[120],
                                  int16_t pcmOut[TETRAPOL_FRAME_SAMPLES]);

static uint32_t rng_state = 0x12345678u;
static uint32_t xorshift32(void)
{
    uint32_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rng_state = x;
    return x;
}

int main(void)
{
    tetrapolRpcelp_t ref;
    tetrapolRpcelpQ_t fix;
    tetrapol_rpcelpReset(&ref);
    tetrapol_rpcelpQ_reset(&fix);

    printf("sizeof(tetrapolRpcelp_t  float) = %zu bytes\n", sizeof(ref));
    printf("sizeof(tetrapolRpcelpQ_t fixed) = %zu bytes (saved %zu bytes)\n",
           sizeof(fix), sizeof(ref) - sizeof(fix));

    const int nFrames = 200;
    double sumRef2 = 0.0, sumErr2 = 0.0, sumRefFix = 0.0, sumFix2 = 0.0;
    int maxAbsErr = 0;

    for (int f = 0; f < nFrames; f++) {
        uint8_t bits[120];
        for (int i = 0; i < 120; i++) {
            bits[i] = (uint8_t)(xorshift32() & 1u);
        }
        int16_t pcmRef[TETRAPOL_FRAME_SAMPLES];
        int16_t pcmFix[TETRAPOL_FRAME_SAMPLES];
        tetrapol_rpcelpDecode(&ref, bits, pcmRef);
        tetrapol_rpcelpQ_decode(&fix, bits, pcmFix);

        for (int i = 0; i < (int)TETRAPOL_FRAME_SAMPLES; i++) {
            int e = (int)pcmRef[i] - (int)pcmFix[i];
            int ae = (e < 0) ? -e : e;
            if (ae > maxAbsErr)
                maxAbsErr = ae;
            sumRef2   += (double)pcmRef[i] * (double)pcmRef[i];
            sumFix2   += (double)pcmFix[i] * (double)pcmFix[i];
            sumRefFix += (double)pcmRef[i] * (double)pcmFix[i];
            sumErr2   += (double)e * (double)e;
        }
    }

    double rmsErr = sqrt(sumErr2 / (nFrames * TETRAPOL_FRAME_SAMPLES));
    double snrDb  = (sumErr2 > 0.0) ? (10.0 * log10(sumRef2 / sumErr2)) : 999.0;
    double corr   = sumRefFix / sqrt(sumRef2 * sumFix2);

    printf("Frames tested : %d (%d samples)\n", nFrames, nFrames * (int)TETRAPOL_FRAME_SAMPLES);
    printf("Max abs error : %d LSB\n", maxAbsErr);
    printf("RMS error     : %.2f LSB\n", rmsErr);
    printf("SNR           : %.2f dB\n", snrDb);
    printf("Correlation   : %.6f\n", corr);
    return (snrDb > 25.0 && corr > 0.995) ? 0 : 1;
}
