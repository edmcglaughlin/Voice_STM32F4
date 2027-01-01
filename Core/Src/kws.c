/**
 * kws.c - threads, request handling and enrollment/recognition flow
 *
 *  ISR (audio_in.c)     PDM -> PCM ring, semaphore every 10 ms
 *        |
 *  KWS feat thread      KwsFeat_Frame -> KwsEp_Process
 *        |  utterance buffers: 2 slots, handed over by slot index
 *        v
 *  s_reqQ  <-- also KWS_Enroll / KWS_Cancel / KWS_DeleteWord / KWS_EraseAll
 *        |
 *  KWS recog thread     CMN -> DTW vs flash templates -> token to app queue
 *                       (or, while enrolling: consistency check -> flash)
 *
 * Every flash operation stalls the CPU and so loses audio; the recognizer
 * bumps s_epoch afterwards, and the feature thread then drops whatever
 * utterance it was collecting and waits for quiet before listening again.
 */
#include <string.h>
#include <stdio.h>
#include "rtx_os.h"
#include "audio_in.h"
#include "mfcc_tables.h"
#include "kws.h"
#include "kws_features.h"
#include "kws_endpoint.h"
#include "kws_match.h"
#include "kws_store.h"

#if MFCC_FRAME_LEN != AUDIO_FRAME_LEN
#error "MFCC tables were generated for a different frame length than AUDIO_FRAME_LEN"
#endif
#if MFCC_FS != AUDIO_FS_HZ
#error "MFCC tables were generated for a different sample rate"
#endif
#ifndef KWS_LEVEL_LOG
#define KWS_LEVEL_LOG 0      /* 1 = print levels 10x/s while debugging */
#endif

#if AUDIO_HOP != (AUDIO_FS_HZ / 100U)
#error "kws_config.h frame counts assume a 10 ms hop"
#endif

/* ------------------------------------------------------------------ */
/* requests                                                            */
/* ------------------------------------------------------------------ */
enum {
    REQ_UTTERANCE = 1,   /* a = slot                    */
    REQ_ENROLL,          /* a = word, b = takes, c = replace */
    REQ_CANCEL,
    REQ_DELETE,          /* a = word                    */
    REQ_ERASE_ALL
};

typedef struct {
    uint8_t type;
    uint8_t a;
    uint8_t b;
    uint8_t c;
} kws_req_t;

#define NUM_SLOTS     2U
#define REQ_Q_LEN     8U

kws_stats_t g_kwsStats;

static kws_utt_t          s_utt[NUM_SLOTS];
static uint32_t           s_qbuf[(KWS_MAX_FRAMES * KWS_NCOEF + 1U) / 2U]; /* int16, 4-aligned */
static osMessageQueueId_t s_tokenQ;
static osMessageQueueId_t s_reqQ;
static osMessageQueueId_t s_freeQ;
static volatile uint32_t  s_epoch;
static volatile uint32_t  s_allowMask = 0xFFFFFFFFUL;

/* static RTX objects: no dependence on RTX dynamic memory sizes */
static osRtxThread_t       s_featTcb;
static uint64_t            s_featStack[KWS_FEATURE_STACK / 8U];
static osRtxThread_t       s_recogTcb;
static uint64_t            s_recogStack[KWS_RECOG_STACK / 8U];
static osRtxMessageQueue_t s_reqQcb;
static uint32_t            s_reqQmem[osRtxMessageQueueMemSize(REQ_Q_LEN, sizeof(kws_req_t)) / 4U];
static osRtxMessageQueue_t s_freeQcb;
static uint32_t            s_freeQmem[osRtxMessageQueueMemSize(NUM_SLOTS, sizeof(uint8_t)) / 4U];

/* ------------------------------------------------------------------ */
/* events                                                              */
/* ------------------------------------------------------------------ */
__WEAK void KWS_OnEvent(const kws_event_t *ev)
{
    (void)ev;
}

static void emit(kws_event_type_t type, int word, int detail)
{
    kws_event_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.type       = type;
    ev.word       = word;
    ev.detail     = detail;
    ev.secondWord = -1;
    KWS_OnEvent(&ev);
}

/* ------------------------------------------------------------------ */
/* feature thread                                                      */
/* ------------------------------------------------------------------ */
static void slot_free(kws_utt_t *u)
{
    uint8_t idx = (uint8_t)(u - s_utt);
    (void)osMessageQueuePut(s_freeQ, &idx, 0U, 0U);
}

static kws_utt_t *slot_acquire(void *ctx)
{
    uint8_t idx;
    (void)ctx;
    if (osMessageQueueGet(s_freeQ, &idx, NULL, 0U) != osOK) {
        g_kwsStats.noBuffer++;
        return NULL;
    }
    return &s_utt[idx];
}

static void feature_thread(void *arg)
{
    static int16_t pcm[AUDIO_FRAME_LEN + 1U];
    static kws_ep_t ep;
    float coef[KWS_NCOEF];
    float energy;
    uint32_t epoch;
    (void)arg;

    (void)KwsFeat_Init();
    KwsEp_Init(&ep, slot_acquire, NULL);
    epoch = s_epoch;

    if (AudioIn_Start() != 0) {
        g_kwsStats.audioErrors++;
    }

    for (;;) {
        kws_utt_t *out;
        int rc = AudioIn_WaitFrameI16(pcm, 100U);

        if (rc == AUDIO_DUPLICATE) {
            continue;
        }
        if (rc != AUDIO_OK) {               /* timeout (flash stall) or overrun */
            g_kwsStats.audioErrors++;
            continue;
        }

        if (epoch != s_epoch) {             /* flash op happened: audio gap */
            kws_utt_t *held = KwsEp_Reset(&ep);
            epoch = s_epoch;
            if (held != NULL) {
                slot_free(held);
            }
        }

        KwsFeat_Frame(pcm, &energy, coef);

#if KWS_LEVEL_LOG
        /* 10x per second: frame energy, noise floor, endpoint state, peak.
         * Needs printf retargeted (ITM/SWO or UART). */
        {
            static uint32_t logCount;
            if ((++logCount % 10U) == 0U) {
                int32_t peak = 0;
                uint32_t k;
                for (k = 1; k <= AUDIO_FRAME_LEN; k++) {
                    int32_t a = (pcm[k] < 0) ? -(int32_t)pcm[k] : (int32_t)pcm[k];
                    if (a > peak) peak = a;
                }
                printf("E %5.1f dB  floor %5.1f  start>%5.1f  state %d  peak %5ld\n",
                       (double)energy, (double)ep.floorDb,
                       (double)(ep.floorDb + KWS_START_DB), (int)ep.state, (long)peak);
            }
        }
#endif

        switch (KwsEp_Process(&ep, energy, coef, &out)) {
        case KWS_EP_DONE: {
            kws_req_t req = { REQ_UTTERANCE, (uint8_t)(out - s_utt), 0U, 0U };
            g_kwsStats.utterances++;
            if (osMessageQueuePut(s_reqQ, &req, 0U, 0U) != osOK) {
                g_kwsStats.noBuffer++;
                slot_free(out);
            }
            break;
        }
        case KWS_EP_DISCARDED:
            g_kwsStats.discarded++;
            slot_free(out);
            break;
        default:
            break;
        }
    }
}

/* ------------------------------------------------------------------ */
/* recognizer thread                                                   */
/* ------------------------------------------------------------------ */
typedef struct {
    bool     active;
    uint16_t word;
    uint8_t  takes;
    uint8_t  done;
    bool     replace;
    uint8_t  rejectRun;      /* consecutive inconsistent takes */
} enroll_t;

static enroll_t s_enroll;

static void store_changed(void)
{
    s_epoch++;
}

/* Smallest DTW cost from u to the stored templates of one word */
static float best_cost_for_word(const kws_utt_t *u, uint16_t word)
{
    uint32_t n, i;
    const kws_tpl_t *t = KwsStore_List(&n);
    float best = KWS_COST_INF;
    for (i = 0; i < n; i++) {
        if (t[i].word == word) {
            float c = KwsMatch_Dtw(u, &t[i], KWS_COST_INF);
            if (c < best) {
                best = c;
            }
        }
    }
    return best;
}

static void send_token(kws_token_t tok)
{
    if (s_tokenQ != NULL) {
        (void)osMessageQueuePut(s_tokenQ, &tok, 0U, 0U);
    }
}

static void recognize(kws_utt_t *u)
{
    kws_event_t ev;
    kws_result_t r;
    uint32_t n;
    const kws_tpl_t *t;

    memset(&ev, 0, sizeof(ev));
    ev.nframes    = u->nframes;
    ev.word       = -1;
    ev.secondWord = -1;

    if (u->flags & KWS_UTT_TOO_LONG) {
        ev.type   = KWS_EV_NO_MATCH;
        ev.detail = KWS_REJ_TOO_LONG;
        KWS_OnEvent(&ev);
        send_token(KWS_TOKEN_NO_MATCH);
        return;
    }

    KwsMatch_Cmn(u);
    t = KwsStore_List(&n);
    KwsMatch_Classify(u, t, n, s_allowMask, &r);

    ev.word       = r.word;
    ev.cost       = r.cost;
    ev.secondWord = r.secondWord;
    ev.secondCost = r.secondCost;

    if (r.accepted) {
        kws_token_t tok = (kws_token_t)r.word;
        ev.type = KWS_EV_MATCH;
        if ((s_tokenQ == NULL) || (osMessageQueuePut(s_tokenQ, &tok, 0U, 0U) != osOK)) {
            ev.type = KWS_EV_TOKEN_DROPPED;
        }
    } else {
        ev.type = KWS_EV_NO_MATCH;
        if (r.word < 0) {
            ev.detail = KWS_REJ_NO_TEMPLATES;
        } else if (r.cost > KWS_ACCEPT_COST) {
            ev.detail = KWS_REJ_COST;
        } else {
            ev.detail = KWS_REJ_AMBIGUOUS;
        }
        send_token(KWS_TOKEN_NO_MATCH);
    }
    KWS_OnEvent(&ev);
}

static void enroll_take(kws_utt_t *u)
{
    kws_event_t ev;
    int rc;

    memset(&ev, 0, sizeof(ev));
    ev.word       = s_enroll.word;
    ev.takes      = s_enroll.takes;
    ev.take       = s_enroll.done;
    ev.nframes    = u->nframes;
    ev.secondWord = -1;

    if (u->flags & KWS_UTT_TOO_LONG) {
        ev.type   = KWS_EV_ENROLL_TAKE_REJECTED;
        ev.detail = KWS_REJ_TOO_LONG;
        KWS_OnEvent(&ev);
        return;
    }

    KwsMatch_Cmn(u);

    /* Compare with what's already stored for this word, so a cough or a
     * different word doesn't become a template */
    if (KwsStore_WordCount(s_enroll.word) > 0U) {
        ev.cost = best_cost_for_word(u, s_enroll.word);
        if (ev.cost > KWS_ENROLL_CONSIST_COST) {
            ev.type   = KWS_EV_ENROLL_TAKE_REJECTED;
            ev.detail = KWS_REJ_INCONSISTENT;
            KWS_OnEvent(&ev);
            /* Twice in a row: the first take was probably the bad one.
             * Start the word over (only if we're replacing it anyway). */
            if ((++s_enroll.rejectRun >= 2U) && s_enroll.replace) {
                (void)KwsStore_DeleteWord(s_enroll.word);
                store_changed();
                s_enroll.done = 0U;
                s_enroll.rejectRun = 0U;
                emit(KWS_EV_ENROLL_RESTART, s_enroll.word, 0);
            }
            return;
        }
    }
    s_enroll.rejectRun = 0U;

    KwsMatch_Quantize(u, (int16_t *)s_qbuf);
    rc = KwsStore_Append(s_enroll.word, (const int16_t *)s_qbuf, u->nframes);
    store_changed();

    if (rc != KWS_STORE_OK) {
        ev.type   = KWS_EV_ENROLL_TAKE_REJECTED;
        ev.detail = KWS_REJ_STORE;
        KWS_OnEvent(&ev);
        emit(KWS_EV_STORE_ERROR, s_enroll.word, rc);
        s_enroll.active = false;               /* full or broken: stop */
        emit(KWS_EV_ENROLL_CANCELLED, s_enroll.word, 0);
        return;
    }

    s_enroll.done++;
    ev.type = KWS_EV_ENROLL_TAKE_OK;
    ev.take = s_enroll.done;
    KWS_OnEvent(&ev);

    if (s_enroll.done >= s_enroll.takes) {
        s_enroll.active = false;
        ev.type = KWS_EV_ENROLL_DONE;
        KWS_OnEvent(&ev);
    }
}

static void handle_request(const kws_req_t *req)
{
    switch (req->type) {
    case REQ_UTTERANCE: {
        kws_utt_t *u = &s_utt[req->a];
        if (s_enroll.active) {
            enroll_take(u);
        } else {
            recognize(u);
        }
        slot_free(u);
        break;
    }
    case REQ_ENROLL: {
        kws_event_t ev;
        if (req->c != 0U) {
            (void)KwsStore_DeleteWord(req->a);
            store_changed();
        }
        s_enroll.active    = true;
        s_enroll.word      = req->a;
        s_enroll.takes     = req->b;
        s_enroll.done      = 0U;
        s_enroll.replace   = (req->c != 0U);
        s_enroll.rejectRun = 0U;
        memset(&ev, 0, sizeof(ev));
        ev.type       = KWS_EV_ENROLL_START;
        ev.word       = req->a;
        ev.takes      = req->b;
        ev.secondWord = -1;
        KWS_OnEvent(&ev);
        break;
    }
    case REQ_CANCEL:
        if (s_enroll.active) {
            s_enroll.active = false;
            emit(KWS_EV_ENROLL_CANCELLED, s_enroll.word, 0);
        }
        break;
    case REQ_DELETE: {
        int rc = KwsStore_DeleteWord(req->a);
        store_changed();
        emit((rc == KWS_STORE_OK) ? KWS_EV_WORD_DELETED : KWS_EV_STORE_ERROR,
             req->a, rc);
        break;
    }
    case REQ_ERASE_ALL: {
        int rc = KwsStore_EraseAll();
        store_changed();
        s_enroll.active = false;
        emit((rc == KWS_STORE_OK) ? KWS_EV_ERASED : KWS_EV_STORE_ERROR, -1, rc);
        break;
    }
    default:
        break;
    }
}

static void recog_thread(void *arg)
{
    kws_req_t req;
    uint32_t n;
    int rc;
    (void)arg;

    rc = KwsStore_Init();          /* may erase flash on first boot */
    store_changed();
    if (rc < 0) {
        emit(KWS_EV_STORE_ERROR, -1, rc);
    } else {
        kws_event_t ev;
        if (rc == 1) {
            emit(KWS_EV_STORE_FORMATTED, -1, 0);
        }
        (void)KwsStore_List(&n);
        memset(&ev, 0, sizeof(ev));
        ev.type = KWS_EV_READY;
        ev.word = -1;
        ev.secondWord = -1;
        ev.take = n;
        KWS_OnEvent(&ev);
    }

    for (;;) {
        uint32_t timeout = osWaitForever;
        osStatus_t st;

        if (s_enroll.active) {
            timeout = (KWS_ENROLL_TIMEOUT_MS * osKernelGetTickFreq()) / 1000U;
        }
        st = osMessageQueueGet(s_reqQ, &req, NULL, timeout);
        if (st == osErrorTimeout) {
            if (s_enroll.active) {
                s_enroll.active = false;
                emit(KWS_EV_ENROLL_CANCELLED, s_enroll.word, 0);
            }
            continue;
        }
        if (st == osOK) {
            handle_request(&req);
        }
    }
}

/* ------------------------------------------------------------------ */
/* public                                                              */
/* ------------------------------------------------------------------ */
int KWS_Init(osMessageQueueId_t tokenQueue)
{
    static const osMessageQueueAttr_t reqAttr = {
        .name = "KWS req", .cb_mem = &s_reqQcb, .cb_size = sizeof(s_reqQcb),
        .mq_mem = s_reqQmem, .mq_size = sizeof(s_reqQmem)
    };
    static const osMessageQueueAttr_t freeAttr = {
        .name = "KWS free", .cb_mem = &s_freeQcb, .cb_size = sizeof(s_freeQcb),
        .mq_mem = s_freeQmem, .mq_size = sizeof(s_freeQmem)
    };
    static const osThreadAttr_t featAttr = {
        .name = "KWS feat", .cb_mem = &s_featTcb, .cb_size = sizeof(s_featTcb),
        .stack_mem = s_featStack, .stack_size = sizeof(s_featStack),
        .priority = KWS_FEATURE_PRIO
    };
    static const osThreadAttr_t recogAttr = {
        .name = "KWS recog", .cb_mem = &s_recogTcb, .cb_size = sizeof(s_recogTcb),
        .stack_mem = s_recogStack, .stack_size = sizeof(s_recogStack),
        .priority = KWS_RECOG_PRIO
    };
    uint8_t i;

    s_tokenQ = tokenQueue;
    memset(&g_kwsStats, 0, sizeof(g_kwsStats));
    memset(&s_enroll, 0, sizeof(s_enroll));

    if (AudioIn_Init() != 0) {
        return KWS_EINIT;
    }
    s_reqQ  = osMessageQueueNew(REQ_Q_LEN, sizeof(kws_req_t), &reqAttr);
    s_freeQ = osMessageQueueNew(NUM_SLOTS, sizeof(uint8_t), &freeAttr);
    if ((s_reqQ == NULL) || (s_freeQ == NULL)) {
        return KWS_EINIT;
    }
    for (i = 0; i < NUM_SLOTS; i++) {
        (void)osMessageQueuePut(s_freeQ, &i, 0U, 0U);
    }
    if (osThreadNew(recog_thread, NULL, &recogAttr) == NULL) {
        return KWS_EINIT;
    }
    if (osThreadNew(feature_thread, NULL, &featAttr) == NULL) {
        return KWS_EINIT;
    }
    return KWS_OK;
}

static int post(uint8_t type, uint8_t a, uint8_t b, uint8_t c)
{
    kws_req_t req = { type, a, b, c };
    if (s_reqQ == NULL) {
        return KWS_EINIT;
    }
    return (osMessageQueuePut(s_reqQ, &req, 0U, 0U) == osOK) ? KWS_OK : KWS_EBUSY;
}

int KWS_Enroll(uint16_t word, uint8_t takes, bool replace)
{
    if (word >= KWS_MAX_WORDS) {
        return KWS_EARG;
    }
    if (takes == 0U) {
        takes = (uint8_t)KWS_DEFAULT_REPS;
    }
    return post(REQ_ENROLL, (uint8_t)word, takes, replace ? 1U : 0U);
}

int KWS_Cancel(void)
{
    return post(REQ_CANCEL, 0U, 0U, 0U);
}

int KWS_DeleteWord(uint16_t word)
{
    if (word >= KWS_MAX_WORDS) {
        return KWS_EARG;
    }
    return post(REQ_DELETE, (uint8_t)word, 0U, 0U);
}

int KWS_EraseAll(void)
{
    return post(REQ_ERASE_ALL, 0U, 0U, 0U);
}

void KWS_SetAllowedWords(uint32_t mask)
{
    s_allowMask = mask;          /* single 32-bit store: atomic on Cortex-M */
}
