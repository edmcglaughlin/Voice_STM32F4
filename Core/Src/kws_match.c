/**
 * kws_match.c - CMN, DTW, decision
 *
 * DTW uses the symmetric step pattern
 *     D(i,j) = min( D(i-1,j-1) + 2d,  D(i-1,j) + d,  D(i,j-1) + d )
 * so every complete path weighs exactly n + m frame distances, and
 * D(n,m) / (n + m) is a true average distance per frame. Costs only grow
 * along a path, so the smallest value in a row is a lower bound on the final
 * cost: once it passes the abandon limit the template can be skipped.
 */
#include <math.h>
#include <string.h>
#include "kws_match.h"

static float s_prev[KWS_MAX_FRAMES + 1U];
static float s_cur[KWS_MAX_FRAMES + 1U];

void KwsMatch_Cmn(kws_utt_t *u)
{
    float mean[KWS_NCOEF];
    uint32_t i, k;

    if (u->nframes == 0U) {
        return;
    }
    memset(mean, 0, sizeof(mean));
    for (i = 0; i < u->nframes; i++) {
        for (k = 0; k < KWS_NCOEF; k++) {
            mean[k] += u->c[i][k];
        }
    }
    for (k = 0; k < KWS_NCOEF; k++) {
        mean[k] /= (float)u->nframes;
    }
    for (i = 0; i < u->nframes; i++) {
        for (k = 0; k < KWS_NCOEF; k++) {
            u->c[i][k] -= mean[k];
        }
    }
}

void KwsMatch_Quantize(const kws_utt_t *u, int16_t *dst)
{
    uint32_t i, k;
    for (i = 0; i < u->nframes; i++) {
        for (k = 0; k < KWS_NCOEF; k++) {
            float q = u->c[i][k] * KWS_Q_SCALE;
            if (q >  32767.0f) q =  32767.0f;
            if (q < -32768.0f) q = -32768.0f;
            *dst++ = (int16_t)lrintf(q);
        }
    }
}

static float frame_dist(const float *a, const int16_t *b)
{
    const float inv = 1.0f / KWS_Q_SCALE;
    float acc = 0.0f;
    uint32_t k;
    for (k = 0; k < KWS_NCOEF; k++) {
        float t = a[k] - (float)b[k] * inv;
        acc += t * t;
    }
    return sqrtf(acc);
}

float KwsMatch_Dtw(const kws_utt_t *u, const kws_tpl_t *t, float abandon)
{
    const uint32_t n = u->nframes;
    const uint32_t m = t->nframes;
    const float    limit = abandon * (float)(n + m);
    uint32_t longer = (n > m) ? n : m;
    uint32_t diff   = (n > m) ? (n - m) : (m - n);
    uint32_t band   = (longer * KWS_BAND_PCT) / 100U;
    uint32_t i, j;

    if ((n == 0U) || (m == 0U) || (n > KWS_MAX_FRAMES) || (m > KWS_MAX_FRAMES)) {
        return KWS_COST_INF;
    }
    if (band < diff) {
        band = diff;              /* end cell must stay reachable */
    }
    band += 1U;

    for (j = 0; j <= m; j++) {
        s_prev[j] = KWS_COST_INF;
    }
    s_prev[0] = 0.0f;

    for (i = 1; i <= n; i++) {
        uint32_t jc = (i * m + n / 2U) / n;        /* band centre */
        uint32_t lo = (jc > band) ? (jc - band) : 1U;
        uint32_t hi = jc + band;
        float rowMin = KWS_COST_INF;

        if (lo < 1U) lo = 1U;
        if (hi > m)  hi = m;

        for (j = 0; j <= m; j++) {
            s_cur[j] = KWS_COST_INF;
        }
        for (j = lo; j <= hi; j++) {
            float d    = frame_dist(u->c[i - 1U], &t->data[(j - 1U) * KWS_NCOEF]);
            float diag = s_prev[j - 1U] + 2.0f * d;
            float up   = s_prev[j] + d;
            float left = s_cur[j - 1U] + d;
            float best = diag;
            if (up < best)   best = up;
            if (left < best) best = left;
            s_cur[j] = best;
            if (best < rowMin) rowMin = best;
        }
        if (rowMin > limit) {
            return KWS_COST_INF;                   /* can't come back under */
        }
        memcpy(s_prev, s_cur, sizeof(float) * (m + 1U));
    }

    if (s_prev[m] >= KWS_COST_INF) {
        return KWS_COST_INF;
    }
    return s_prev[m] / (float)(n + m);
}

void KwsMatch_Classify(const kws_utt_t *u, const kws_tpl_t *tpl, uint32_t count,
                       uint32_t allowMask, kws_result_t *res)
{
    float wordBest[KWS_MAX_WORDS];
    /* Above this, a template can neither be accepted nor be a close enough
     * second to cause a rejection, so DTW may stop early. */
    const float abandon = KWS_ACCEPT_COST / KWS_MAX_RATIO;
    uint32_t i;
    int w;

    for (w = 0; w < (int)KWS_MAX_WORDS; w++) {
        wordBest[w] = KWS_COST_INF;
    }

    for (i = 0; i < count; i++) {
        float ratio, c;
        if ((tpl[i].word >= KWS_MAX_WORDS) ||
            ((allowMask & (1UL << tpl[i].word)) == 0U)) {
            continue;
        }
        ratio = (float)u->nframes / (float)tpl[i].nframes;
        if ((ratio > KWS_MAX_LEN_RATIO) || (ratio < 1.0f / KWS_MAX_LEN_RATIO)) {
            continue;
        }
        c = KwsMatch_Dtw(u, &tpl[i], abandon);
        if (c < wordBest[tpl[i].word]) {
            wordBest[tpl[i].word] = c;
        }
    }

    res->word = -1;       res->cost = KWS_COST_INF;
    res->secondWord = -1; res->secondCost = KWS_COST_INF;
    for (w = 0; w < (int)KWS_MAX_WORDS; w++) {
        if (wordBest[w] < res->cost) {
            res->secondWord = res->word;  res->secondCost = res->cost;
            res->word = w;                res->cost = wordBest[w];
        } else if (wordBest[w] < res->secondCost) {
            res->secondWord = w;          res->secondCost = wordBest[w];
        }
    }
    if (res->cost >= KWS_COST_INF) {
        res->word = -1;
    }

    res->accepted = (res->word >= 0) &&
                    (res->cost <= KWS_ACCEPT_COST) &&
                    ((res->secondWord < 0) ||
                     (res->cost < KWS_MAX_RATIO * res->secondCost));
}
