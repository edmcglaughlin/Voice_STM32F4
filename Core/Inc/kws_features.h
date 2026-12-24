/**
 * kws_features.h - per-frame features: pre-emphasis, log energy, MFCC
 *
 * Pure DSP, no RTOS: also builds on a PC for testing.
 */
#ifndef KWS_FEATURES_H
#define KWS_FEATURES_H

#include <stdint.h>
#include "kws_config.h"

/* 0 = OK, <0 = arm_mfcc_init failed */
int  KwsFeat_Init(void);

/* pcm: MFCC_FRAME_LEN + 1 samples, pcm[0] = sample before the frame
 *      (exactly what AudioIn_WaitFrameI16 delivers).
 * energyDb: out, 10*log10(mean square of the pre-emphasized frame + 1)
 * coef:     out, KWS_NCOEF cepstral coefficients (c1..c12)              */
void KwsFeat_Frame(const int16_t *pcm, float *energyDb, float *coef);

#endif /* KWS_FEATURES_H */
