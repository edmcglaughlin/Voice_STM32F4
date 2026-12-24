/**
 * kws_endpoint.h - energy-based utterance detection on 10 ms frames
 *
 * Pure logic, no RTOS. Feed it one frame at a time; it collects the MFCC
 * frames of one utterance (with pre-roll before the onset and a little
 * post-roll after the last loud frame) into a buffer it gets from the caller.
 */
#ifndef KWS_ENDPOINT_H
#define KWS_ENDPOINT_H

#include <stdint.h>
#include "kws_config.h"

#define KWS_UTT_TOO_LONG   0x01U    /* hit KWS_MAX_FRAMES before going quiet */

typedef struct {
    uint16_t nframes;
    uint8_t  flags;
    float    c[KWS_MAX_FRAMES][KWS_NCOEF];
} kws_utt_t;

/* Called at speech onset. Return a buffer, or NULL to ignore this utterance. */
typedef kws_utt_t *(*kws_acquire_fn)(void *ctx);

typedef enum {
    KWS_EP_NONE = 0,     /* nothing to report                                   */
    KWS_EP_STARTED,      /* speech onset, buffer acquired                       */
    KWS_EP_DONE,         /* utterance complete: *out holds it                  */
    KWS_EP_DISCARDED     /* too short to be a word: *out holds the buffer,     */
                         /* which the caller should simply free                */
} kws_ep_result_t;

typedef enum {
    EP_CALIBRATE = 0,
    EP_IDLE,
    EP_ACTIVE,
    EP_WAIT_QUIET        /* after a too-long or ignored utterance */
} kws_ep_state_t;

typedef struct {
    kws_ep_state_t state;
    float          floorDb;
    uint32_t       count;        /* calibration frames / onset run      */
    uint32_t       quiet;        /* consecutive quiet frames            */
    uint32_t       lastLoud;     /* index in utt of last loud frame     */
    uint32_t       firstLoud;    /* index in utt where onset run began  */
    kws_utt_t     *utt;
    kws_acquire_fn acquire;
    void          *ctx;
    /* pre-roll history */
    float          hist[KWS_PREROLL_FRAMES][KWS_NCOEF];
    uint32_t       histCount;    /* total frames pushed (wraps fine)    */
} kws_ep_t;

void KwsEp_Init(kws_ep_t *ep, kws_acquire_fn acquire, void *ctx);

/* Drop any utterance in progress after an audio gap, then wait for a
 * hangover's worth of quiet before listening again (noise floor kept).
 * If an utterance buffer was held, it is returned (caller must free it),
 * else NULL. */
kws_utt_t *KwsEp_Reset(kws_ep_t *ep);

/* Process one frame. On KWS_EP_DONE / KWS_EP_DISCARDED, *out receives the
 * buffer and ownership passes to the caller; otherwise *out is NULL. */
kws_ep_result_t KwsEp_Process(kws_ep_t *ep, float energyDb, const float *coef,
                              kws_utt_t **out);

#endif /* KWS_ENDPOINT_H */
