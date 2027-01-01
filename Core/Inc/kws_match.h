/**
 * kws_match.h - cepstral mean normalization, DTW and the match decision
 *
 * Pure logic, no RTOS or flash access: templates are passed in as a list,
 * so the same code runs on a PC test harness.
 */
#ifndef KWS_MATCH_H
#define KWS_MATCH_H

#include <stdint.h>
#include "kws_config.h"
#include "kws_endpoint.h"

#define KWS_COST_INF   1.0e30f

/* One stored template: int16 frames (value = coefficient * KWS_Q_SCALE) */
typedef struct {
    const int16_t *data;      /* nframes * KWS_NCOEF, row-major */
    uint16_t       word;
    uint16_t       nframes;
} kws_tpl_t;

typedef struct {
    int      word;            /* best word, or -1 if nothing comparable     */
    float    cost;            /* its cost (average distance per frame)      */
    int      secondWord;      /* best different word, or -1                 */
    float    secondCost;
    int      accepted;        /* 1 if cost and ratio tests pass             */
} kws_result_t;

/* Subtract each coefficient's mean over the utterance, in place */
void  KwsMatch_Cmn(kws_utt_t *u);

/* Quantize an utterance to template format (dst: nframes * KWS_NCOEF) */
void  KwsMatch_Quantize(const kws_utt_t *u, int16_t *dst);

/* DTW cost of utterance vs template: total symmetric path cost / (n + m),
 * i.e. average Euclidean distance per frame. Gives up and returns
 * KWS_COST_INF once the cost is certain to exceed 'abandon'. */
float KwsMatch_Dtw(const kws_utt_t *u, const kws_tpl_t *t, float abandon);

/* Compare against every template whose word is set in allowMask (bit w =
 * word w), keep the best template per word, then apply KWS_ACCEPT_COST and
 * KWS_MAX_RATIO. Words outside the mask are never considered, so they can't
 * win and can't make the result ambiguous. */
void  KwsMatch_Classify(const kws_utt_t *u, const kws_tpl_t *tpl, uint32_t count,
                        uint32_t allowMask, kws_result_t *res);

#endif /* KWS_MATCH_H */
