/**
 * app_sm.c - LED command state machine (see app_sm.h for the behaviour)
 */
#include <string.h>
#include "app_sm.h"

/* Clockwise ring, starting at blue, with the micro-USB (OTG) connector at the
 * bottom: blue (bottom) -> green (left) -> orange (top) -> red (right).
 * Values are color indices (token - TOK_RED). */
static const uint8_t s_ring[4] = {
    TOK_BLUE - TOK_RED, TOK_GREEN - TOK_RED, TOK_ORANGE - TOK_RED, TOK_RED - TOK_RED
};

static bool due(uint32_t deadline, uint32_t now)
{
    return (int32_t)(now - deadline) >= 0;
}

static bool any_blinking(const app_sm_t *sm)
{
    uint32_t i;
    for (i = 0; i < 4U; i++) {
        if (sm->mode[i] == LM_BLINK) {
            return true;
        }
    }
    return false;
}

static void model_reset(app_sm_t *sm)
{
    uint32_t i;
    for (i = 0; i < 4U; i++) {
        sm->mode[i] = LM_OFF;
    }
    sm->rotating = false;
    sm->parse    = P_IDLE;
}

void AppSm_Init(app_sm_t *sm, uint32_t nowMs)
{
    memset(sm, 0, sizeof(*sm));
    model_reset(sm);
    sm->rotDir   = 1;
    sm->rotDue   = nowMs;
    sm->blinkDue = nowMs;
}

/* ------------------------------------------------------------------ */
/* command execution                                                   */
/* ------------------------------------------------------------------ */
static void exec_operation(app_sm_t *sm, uint8_t op, uint8_t color, uint32_t now)
{
    app_led_mode_t m = (op == TOK_LIGHT) ? LM_ON : (op == TOK_BLINK) ? LM_BLINK : LM_OFF;
    bool wasBlinking;
    uint32_t i;

    if (sm->rotating) {
        /* freeze: the LED lit right now stays on, the rest go off */
        for (i = 0; i < 4U; i++) {
            sm->mode[i] = LM_OFF;
        }
        sm->mode[s_ring[sm->rotPos]] = LM_ON;
        sm->rotating = false;
    }

    wasBlinking = any_blinking(sm);

    if (color == TOK_ALL) {
        for (i = 0; i < 4U; i++) {
            sm->mode[i] = m;
        }
    } else {
        sm->mode[color - TOK_RED] = m;
    }

    /* First blinking LED starts the shared blink timer in its "on" phase;
     * later ones join whatever phase it's in, so all blink together. */
    if ((m == LM_BLINK) && !wasBlinking) {
        sm->blinkOn  = true;
        sm->blinkDue = now + APP_BLINK_ON_MS;
    }
}

static void exec_rotate(app_sm_t *sm, uint8_t dirTok, uint32_t now)
{
    int8_t d = (dirTok == TOK_RIGHT) ? 1 : -1;
    uint32_t i;

    if (sm->rotating) {
        sm->rotDir = d;       /* opposite: reverse from here; same: no change */
        return;
    }
    for (i = 0; i < 4U; i++) {
        sm->mode[i] = LM_OFF; /* rotate ignores whatever was lit before */
    }
    sm->rotating = true;
    sm->rotPos   = 0U;        /* always start at blue */
    sm->rotDir   = d;
    sm->rotDue   = now + APP_ROTATE_STEP_MS;
}

/* ------------------------------------------------------------------ */
/* parser                                                              */
/* ------------------------------------------------------------------ */
void AppSm_Token(app_sm_t *sm, uint32_t token, uint32_t nowMs)
{
    if (sm->enrolling) {
        return;                              /* commands paused */
    }
    if (token == APP_TOKEN_NO_MATCH) {
        sm->noMatches++;                     /* pending command keeps its timeout */
        return;
    }
    if (token >= TOK_COUNT) {
        sm->ignored++;
        return;
    }

    /* command starters always begin a new command */
    if (TOK_IS_OPERATION(token)) {
        sm->pendingOp = (uint8_t)token;
        sm->parse     = P_WANT_COLOR;
        sm->parseDue  = nowMs + APP_CMD_TIMEOUT_MS;
        return;
    }
    if (token == TOK_ROTATE) {
        sm->parse    = P_WANT_DIR;
        sm->parseDue = nowMs + APP_CMD_TIMEOUT_MS;
        return;
    }

    if ((sm->parse == P_WANT_COLOR) && TOK_IS_COLOR(token)) {
        exec_operation(sm, sm->pendingOp, (uint8_t)token, nowMs);
        sm->parse = P_IDLE;
        return;
    }
    if ((sm->parse == P_WANT_DIR) && TOK_IS_DIRECTION(token)) {
        exec_rotate(sm, (uint8_t)token, nowMs);
        sm->parse = P_IDLE;
        return;
    }

    sm->ignored++;                           /* out of place: ignore */
}

/* ------------------------------------------------------------------ */
/* enrollment feedback                                                 */
/* ------------------------------------------------------------------ */
void AppSm_Enroll(app_sm_t *sm, app_enroll_ev_t ev, uint32_t nowMs)
{
    switch (ev) {
    case APP_ENROLL_START:
        sm->enrolling = true;
        sm->okFlash = sm->rejFlash = false;
        model_reset(sm);                     /* commands start fresh afterwards */
        break;
    case APP_ENROLL_TAKE_OK:
        sm->okFlash = true;
        sm->okUntil = nowMs + APP_FLASH_OK_MS;
        break;
    case APP_ENROLL_TAKE_REJECTED:
        sm->rejFlash = true;
        sm->rejUntil = nowMs + APP_FLASH_REJ_MS;
        break;
    case APP_ENROLL_END:
    default:
        sm->enrolling = false;
        sm->okFlash = sm->rejFlash = false;
        model_reset(sm);                     /* power-up state */
        break;
    }
}

/* ------------------------------------------------------------------ */
/* timers                                                              */
/* ------------------------------------------------------------------ */
void AppSm_Tick(app_sm_t *sm, uint32_t nowMs)
{
    if (sm->okFlash && due(sm->okUntil, nowMs)) {
        sm->okFlash = false;
    }
    if (sm->rejFlash && due(sm->rejUntil, nowMs)) {
        sm->rejFlash = false;
    }

    if ((sm->parse != P_IDLE) && due(sm->parseDue, nowMs)) {
        sm->parse = P_IDLE;                  /* half a command: forget it */
        sm->expired++;
    }

    if (sm->rotating) {
        while (due(sm->rotDue, nowMs)) {
            sm->rotPos = (uint8_t)((sm->rotPos + 4 + sm->rotDir) & 3);
            sm->rotDue += APP_ROTATE_STEP_MS;
        }
    }

    if (any_blinking(sm)) {
        while (due(sm->blinkDue, nowMs)) {
            sm->blinkOn = !sm->blinkOn;
            sm->blinkDue += sm->blinkOn ? APP_BLINK_ON_MS
                                        : (APP_BLINK_PERIOD_MS - APP_BLINK_ON_MS);
        }
    }
}

uint32_t AppSm_MsToNext(const app_sm_t *sm, uint32_t nowMs)
{
    uint32_t best = UINT32_MAX;

#define CONSIDER(cond, deadline) \
    do { if (cond) { int32_t d_ = (int32_t)((deadline) - nowMs); \
                     uint32_t u_ = (d_ > 0) ? (uint32_t)d_ : 0U;   \
                     if (u_ < best) best = u_; } } while (0)

    CONSIDER(sm->okFlash, sm->okUntil);
    CONSIDER(sm->rejFlash, sm->rejUntil);
    CONSIDER(sm->parse != P_IDLE, sm->parseDue);
    CONSIDER(sm->rotating && !sm->enrolling, sm->rotDue);
    CONSIDER(any_blinking(sm) && !sm->enrolling, sm->blinkDue);
#undef CONSIDER
    return best;
}

uint32_t AppSm_Leds(const app_sm_t *sm)
{
    uint32_t leds = 0U;
    uint32_t i;

    if (sm->enrolling) {
        leds = APP_LED_ORANGE;
        if (sm->okFlash)  leds |= APP_LED_BLUE;
        if (sm->rejFlash) leds |= APP_LED_RED;
        return leds;
    }
    if (sm->rotating) {
        return 1U << s_ring[sm->rotPos];
    }
    for (i = 0; i < 4U; i++) {
        if ((sm->mode[i] == LM_ON) || ((sm->mode[i] == LM_BLINK) && sm->blinkOn)) {
            leds |= 1U << i;
        }
    }
    return leds;
}

uint32_t AppSm_AllowedWords(const app_sm_t *sm)
{
    switch (sm->parse) {
    case P_WANT_COLOR:
        return TOK_MASK_STARTERS | TOK_MASK_COLORS;
    case P_WANT_DIR:
#if APP_ROTATE_BLOCKS_LIGHT
        return (TOK_MASK_STARTERS & ~TOK_BIT(TOK_LIGHT)) | TOK_MASK_DIRS;
#else
        return TOK_MASK_STARTERS | TOK_MASK_DIRS;
#endif
    case P_IDLE:
    default:
        return TOK_MASK_STARTERS;
    }
}
