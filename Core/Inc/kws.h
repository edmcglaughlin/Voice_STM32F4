/**
 * kws.h - keyword spotter: enrollment, flash storage and real-time recognition
 *
 * Threads (created by KWS_Init):
 *   "KWS feat"   (KWS_FEATURE_PRIO)  waits on AudioIn frames every 10 ms,
 *                computes energy + MFCC, runs endpoint detection, and hands
 *                each complete utterance to the recognizer
 *   "KWS recog"  (KWS_RECOG_PRIO)    matches utterances against the stored
 *                templates (DTW), records new templates during enrollment,
 *                and owns all flash access
 *
 * On a match the recognizer puts a kws_token_t (the word index) into the
 * message queue passed to KWS_Init; an utterance that was heard but not
 * accepted puts KWS_TOKEN_NO_MATCH. The application's state machine thread
 * reads them from there. The queue must be created with
 * msg_size == sizeof(kws_token_t).
 */
#ifndef KWS_H
#define KWS_H

#include <stdint.h>
#include <stdbool.h>
#include "cmsis_os2.h"
#include "kws_config.h"

typedef uint32_t kws_token_t;          /* matched word: 0 .. KWS_MAX_WORDS-1 */

/* Sent instead of a word when an utterance was heard but not accepted
 * (too long, no allowed word close enough, or ambiguous). */
#define KWS_TOKEN_NO_MATCH   0x100U

#define KWS_OK          0
#define KWS_EBUSY     (-1)             /* request queue full                 */
#define KWS_EARG      (-2)
#define KWS_EINIT     (-3)

typedef enum {
    KWS_EV_READY = 0,          /* store loaded; .take = templates in store     */
    KWS_EV_STORE_FORMATTED,    /* store was empty/invalid and was formatted    */
    KWS_EV_ENROLL_START,       /* .word, .takes = takes requested              */
    KWS_EV_ENROLL_TAKE_OK,     /* .word, .take = takes done so far             */
    KWS_EV_ENROLL_TAKE_REJECTED, /* .word, .detail = kws_reject_t, .cost       */
    KWS_EV_ENROLL_RESTART,     /* takes kept being inconsistent: word cleared  */
    KWS_EV_ENROLL_DONE,        /* .word, .take                                 */
    KWS_EV_ENROLL_CANCELLED,   /* by KWS_Cancel or KWS_ENROLL_TIMEOUT_MS       */
    KWS_EV_MATCH,              /* token sent; .word, .cost, .second*           */
    KWS_EV_NO_MATCH,           /* .word = best guess or -1, .cost, .second*,
                                  .detail = kws_reject_t                       */
    KWS_EV_TOKEN_DROPPED,      /* match found but the token queue was full     */
    KWS_EV_WORD_DELETED,       /* .word                                        */
    KWS_EV_ERASED,             /* all templates erased                         */
    KWS_EV_STORE_ERROR         /* .detail = KWS_STORE_E* code                  */
} kws_event_type_t;

typedef enum {
    KWS_REJ_NONE = 0,
    KWS_REJ_TOO_LONG,          /* utterance hit KWS_MAX_FRAMES                 */
    KWS_REJ_NO_TEMPLATES,      /* nothing comparable stored                    */
    KWS_REJ_COST,              /* best cost above KWS_ACCEPT_COST              */
    KWS_REJ_AMBIGUOUS,         /* best and second-best words too close         */
    KWS_REJ_INCONSISTENT,      /* enrollment take unlike the word's others     */
    KWS_REJ_STORE              /* flash write failed / store full              */
} kws_reject_t;

typedef struct {
    kws_event_type_t type;
    int      word;
    uint32_t take;
    uint32_t takes;
    float    cost;
    int      secondWord;
    float    secondCost;
    int      detail;
    uint32_t nframes;          /* utterance length, 10 ms frames               */
} kws_event_t;

/* Call after osKernelInitialize() and before osKernelStart().
 * Initializes audio capture and creates the threads and queues. Capture
 * starts in the feature thread; the flash store is loaded (and formatted on
 * first use, ~2-4 s) at the start of the recognizer thread. */
int  KWS_Init(osMessageQueueId_t tokenQueue);

/* Requests, callable from any thread. They are queued and handled by the
 * recognizer thread in order; results are reported through KWS_OnEvent. */
int  KWS_Enroll(uint16_t word, uint8_t takes, bool replace);  /* takes 0 = default */
int  KWS_Cancel(void);
int  KWS_DeleteWord(uint16_t word);
int  KWS_EraseAll(void);

/* Restrict recognition to the words whose bits are set (bit w = word w).
 * Takes effect from the next utterance; callable from any thread.
 * Default: all words allowed. Enrollment is not affected. */
void KWS_SetAllowedWords(uint32_t mask);

/* Status hook, called in the recognizer thread. Weak default does nothing;
 * define your own to drive LEDs or log costs while tuning. Keep it short:
 * recognition waits while it runs. */
void KWS_OnEvent(const kws_event_t *ev);

/* Diagnostics */
typedef struct {
    volatile uint32_t utterances;      /* complete utterances detected     */
    volatile uint32_t discarded;       /* too short (clicks, bumps)        */
    volatile uint32_t noBuffer;        /* recognizer busy, utterance lost  */
    volatile uint32_t audioErrors;     /* AudioIn timeouts / overruns      */
} kws_stats_t;
extern kws_stats_t g_kwsStats;

#endif /* KWS_H */
