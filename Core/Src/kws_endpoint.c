/**
 * kws_endpoint.c - energy-based utterance detection
 *
 *  CALIBRATE  average energy of the first KWS_CALIB_FRAMES -> noise floor
 *  IDLE       track the floor; KWS_ONSET_FRAMES in a row above
 *             floor + KWS_START_DB start an utterance, copying in up to
 *             KWS_PREROLL_FRAMES of history so the onset isn't clipped
 *  ACTIVE     append frames; frames above floor + KWS_END_DB are "loud";
 *             KWS_HANGOVER_FRAMES quiet in a row end the utterance, which is
 *             then trimmed to KWS_POSTROLL_FRAMES after the last loud frame
 *  WAIT_QUIET after an utterance that was too long or had no buffer, wait for
 *             a hangover's worth of quiet before listening again, so we never
 *             start in the middle of a word
 *
 * The floor is frozen while speech is present.
 */
#include <string.h>
#include "kws_endpoint.h"

static void hist_push(kws_ep_t *ep, const float *coef)
{
    memcpy(ep->hist[ep->histCount % KWS_PREROLL_FRAMES], coef,
           sizeof(float) * KWS_NCOEF);
    ep->histCount++;
}

void KwsEp_Init(kws_ep_t *ep, kws_acquire_fn acquire, void *ctx)
{
    memset(ep, 0, sizeof(*ep));
    ep->acquire = acquire;
    ep->ctx     = ctx;
    ep->state   = EP_CALIBRATE;
}

kws_utt_t *KwsEp_Reset(kws_ep_t *ep)
{
    kws_utt_t *held = ep->utt;
    ep->utt       = NULL;
    ep->count     = 0;
    ep->quiet     = 0;
    ep->histCount = 0;
    /* A short gap doesn't change the room noise: keep a calibrated floor and
     * just wait for quiet, so we never start in the middle of a word. Only
     * recalibrate if calibration hadn't finished. */
    if (ep->state != EP_CALIBRATE) {
        ep->state = EP_WAIT_QUIET;
    } else {
        ep->floorDb = 0.0f;
    }
    return held;
}

static kws_ep_result_t finish(kws_ep_t *ep, kws_utt_t **out, int tooLong)
{
    kws_utt_t *u = ep->utt;
    uint32_t active = ep->lastLoud - ep->firstLoud + 1U;
    uint32_t end    = ep->lastLoud + 1U + KWS_POSTROLL_FRAMES;

    if (end < u->nframes) {
        u->nframes = (uint16_t)end;
    }
    if (tooLong) {
        u->flags |= KWS_UTT_TOO_LONG;
    }

    ep->utt   = NULL;
    ep->count = 0;
    ep->quiet = 0;
    ep->state = tooLong ? EP_WAIT_QUIET : EP_IDLE;

    *out = u;
    if (!tooLong && (active < KWS_MIN_ACTIVE_FRAMES)) {
        return KWS_EP_DISCARDED;
    }
    return KWS_EP_DONE;
}

kws_ep_result_t KwsEp_Process(kws_ep_t *ep, float energyDb, const float *coef,
                              kws_utt_t **out)
{
    *out = NULL;

    switch (ep->state) {
    case EP_CALIBRATE:
        hist_push(ep, coef);
        ep->floorDb += (energyDb - ep->floorDb) / (float)(ep->count + 1U);
        if (++ep->count >= KWS_CALIB_FRAMES) {
            ep->count = 0;
            ep->state = EP_IDLE;
        }
        return KWS_EP_NONE;

    case EP_IDLE:
        hist_push(ep, coef);
        if (energyDb > ep->floorDb + KWS_START_DB) {
            if (++ep->count >= KWS_ONSET_FRAMES) {
                uint32_t n = KWS_PREROLL_FRAMES;
                uint32_t k;
                kws_utt_t *u;

                if (ep->histCount < n) {
                    n = ep->histCount;
                }
                u = ep->acquire(ep->ctx);
                if (u == NULL) {                  /* nowhere to put it */
                    ep->state = EP_WAIT_QUIET;
                    ep->quiet = 0;
                    return KWS_EP_NONE;
                }
                for (k = 0; k < n; k++) {         /* oldest first */
                    uint32_t h = (ep->histCount - n + k) % KWS_PREROLL_FRAMES;
                    memcpy(u->c[k], ep->hist[h], sizeof(float) * KWS_NCOEF);
                }
                u->nframes   = (uint16_t)n;
                u->flags     = 0;
                ep->utt      = u;
                ep->firstLoud = n - KWS_ONSET_FRAMES;
                ep->lastLoud  = n - 1U;
                ep->quiet     = 0;
                ep->state     = EP_ACTIVE;
                return KWS_EP_STARTED;
            }
        } else {
            ep->count = 0;
            if (energyDb < ep->floorDb) {
                ep->floorDb += KWS_FLOOR_FALL * (energyDb - ep->floorDb);
            } else if (energyDb < ep->floorDb + KWS_END_DB) {
                /* Only near-floor frames may raise the floor: quiet speech
                 * that doesn't quite reach START must not drag it upward. */
                ep->floorDb += KWS_FLOOR_RISE * (energyDb - ep->floorDb);
            }
        }
        return KWS_EP_NONE;

    case EP_ACTIVE: {
        kws_utt_t *u = ep->utt;
        memcpy(u->c[u->nframes], coef, sizeof(float) * KWS_NCOEF);
        u->nframes++;
        if (energyDb > ep->floorDb + KWS_END_DB) {
            ep->lastLoud = u->nframes - 1U;
            ep->quiet    = 0;
        } else {
            ep->quiet++;
        }
        if (ep->quiet >= KWS_HANGOVER_FRAMES) {
            return finish(ep, out, 0);
        }
        if (u->nframes >= KWS_MAX_FRAMES) {
            return finish(ep, out, 1);
        }
        return KWS_EP_NONE;
    }

    case EP_WAIT_QUIET:
    default:
        if (energyDb > ep->floorDb + KWS_END_DB) {
            ep->quiet = 0;
        } else if (++ep->quiet >= KWS_HANGOVER_FRAMES) {
            ep->count     = 0;
            ep->histCount = 0;
            ep->state     = EP_IDLE;
        }
        return KWS_EP_NONE;
    }
}
