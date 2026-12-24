/**
 * kws_features.c - pre-emphasis, frame energy and MFCC via CMSIS-DSP
 *
 * Samples stay at int16 scale (not divided by 32768). Overall gain only moves
 * c0, which is dropped, and large values keep arm_mfcc's 1e-6 log floor
 * negligible in quiet frames.
 */
#include <math.h>
#include "arm_math.h"
#include "mfcc_tables.h"
#include "kws_features.h"

#if MFCC_FFT_LEN != 512
#error "kws_features.c calls arm_mfcc_init_512_f32: change it to match MFCC_FFT_LEN"
#endif
#if MFCC_NB_DCT < (KWS_NCOEF + 1)
#error "MFCC tables produce too few DCT outputs for KWS_NCOEF"
#endif

static arm_mfcc_instance_f32 s_mfcc;
static float32_t s_work[MFCC_FFT_LEN];
static float32_t s_tmp[2U * MFCC_FFT_LEN];   /* FFT_LEN suffices for the rfft build */
static float32_t s_out[MFCC_NB_DCT];

int KwsFeat_Init(void)
{
    arm_status st = arm_mfcc_init_512_f32(&s_mfcc, MFCC_NB_MEL, MFCC_NB_DCT,
                                          mfcc_dct_coefs, mfcc_filter_pos,
                                          mfcc_filter_len, mfcc_filter_coefs,
                                          mfcc_window);
    return (st == ARM_MATH_SUCCESS) ? 0 : -1;
}

void KwsFeat_Frame(const int16_t *pcm, float *energyDb, float *coef)
{
    uint32_t i;
    float32_t power;

    /* Energy for endpoint detection: raw frame, DC removed, NOT
     * pre-emphasized (pre-emphasis cuts voiced speech below ~1 kHz by
     * 10-20 dB while leaving hiss alone, which hides quiet speech). */
    {
        float32_t mean = 0.0f;
        for (i = 1; i <= MFCC_FRAME_LEN; i++) {
            mean += (float32_t)pcm[i];
        }
        mean /= (float32_t)MFCC_FRAME_LEN;
        power = 0.0f;
        for (i = 1; i <= MFCC_FRAME_LEN; i++) {
            float32_t d = (float32_t)pcm[i] - mean;
            power += d * d;
        }
        *energyDb = 10.0f * log10f(power / (float32_t)MFCC_FRAME_LEN + 1.0e-3f);
    }

    /* Pre-emphasis for the MFCCs; pcm[0] is history, pcm[1..] the frame */
    for (i = 0; i < MFCC_FRAME_LEN; i++) {
        s_work[i] = (float32_t)pcm[i + 1U] - KWS_PREEMPH * (float32_t)pcm[i];
    }

    /* Zero-pad to the FFT length (window taps there are zero anyway) */
    for (i = MFCC_FRAME_LEN; i < MFCC_FFT_LEN; i++) {
        s_work[i] = 0.0f;
    }

    arm_mfcc_f32(&s_mfcc, s_work, s_out, s_tmp);   /* overwrites s_work */

    for (i = 0; i < KWS_NCOEF; i++) {
        coef[i] = s_out[i + 1U];                   /* drop c0 */
    }
}
