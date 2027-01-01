/**
 * app_sm.h - LED command state machine (pure logic, no RTOS or HAL)
 *
 * Parses tokens against the grammar in app_tokens.h and drives a model of
 * the four Discovery LEDs. Time is passed in as milliseconds, so the same
 * code runs on the board (app.c) and in a PC test.
 *
 * Behaviour:
 *  - Commands run as soon as they are complete. A pending operation or
 *    "rotate" is discarded after APP_CMD_TIMEOUT_MS without a valid next word.
 *  - "light", "clear", "blink", "rotate" always start a new command; any
 *    other out-of-place word is ignored.
 *  - Operations: each LED keeps its own state (off / on / blink); the last
 *    operation on an LED wins; "all" applies to all four. Blinking LEDs share
 *    one 1 Hz, 75 %-on timer, so they flash together.
 *  - "rotate right|left": a single light chases round the circle, one LED at a
 *    time for APP_ROTATE_STEP_MS each, starting from blue, whatever was lit
 *    before. "right" = clockwise with the board's USB OTG (micro-USB)
 *    connector at the bottom: blue -> green -> orange -> red -> blue.
 *    Rotating in the opposite direction reverses from the current LED; the
 *    same direction changes nothing.
 *  - An operation during rotation stops it and freezes the pattern: the LED
 *    lit at that moment stays on, the others are off; then the operation is
 *    applied.
 *  - Power-up and after enrollment: all off, not rotating.
 *  - While enrolling, the command model is paused and the LEDs show
 *    enrollment feedback only (orange on, blue flash = take accepted, red
 *    flash = take rejected). No LED feedback at all in listening mode.
 */
#ifndef APP_SM_H
#define APP_SM_H

#include <stdint.h>
#include <stdbool.h>
#include "app_tokens.h"

#ifndef APP_ROTATE_STEP_MS
#define APP_ROTATE_STEP_MS     250U
#endif
#ifndef APP_BLINK_PERIOD_MS
#define APP_BLINK_PERIOD_MS   1000U
#endif
#ifndef APP_BLINK_ON_MS
#define APP_BLINK_ON_MS        750U
#endif
#ifndef APP_CMD_TIMEOUT_MS
#define APP_CMD_TIMEOUT_MS    3000U
#endif
#ifndef APP_FLASH_OK_MS
#define APP_FLASH_OK_MS        150U     /* enrollment: take accepted */
#endif
#ifndef APP_FLASH_REJ_MS
#define APP_FLASH_REJ_MS       300U     /* enrollment: take rejected */
#endif
/* After "rotate" the next word is right/left. "light" rhymes with "right",
 * so by default it is not listened for there (say "clear"/"blink"/"rotate",
 * or wait APP_CMD_TIMEOUT_MS, to start something else). Set to 0 to allow it. */
#ifndef APP_ROTATE_BLOCKS_LIGHT
#define APP_ROTATE_BLOCKS_LIGHT  1
#endif

/* LED bits, in the same order as the color tokens */
#define APP_LED_RED     (1U << 0)
#define APP_LED_GREEN   (1U << 1)
#define APP_LED_BLUE    (1U << 2)
#define APP_LED_ORANGE  (1U << 3)

/* Not a word token: sent by KWS when an utterance wasn't accepted.
 * Must equal KWS_TOKEN_NO_MATCH (checked in app.c). */
#define APP_TOKEN_NO_MATCH  0x100U

typedef enum {
    APP_ENROLL_START = 0,
    APP_ENROLL_TAKE_OK,
    APP_ENROLL_TAKE_REJECTED,
    APP_ENROLL_END            /* done, cancelled or erased */
} app_enroll_ev_t;

typedef enum { LM_OFF = 0, LM_ON, LM_BLINK } app_led_mode_t;
typedef enum { P_IDLE = 0, P_WANT_COLOR, P_WANT_DIR } app_parse_t;

typedef struct {
    /* command model */
    app_led_mode_t mode[4];        /* indexed by color: red, green, blue, orange */
    bool     rotating;
    uint8_t  rotPos;               /* index into the clockwise ring           */
    int8_t   rotDir;               /* +1 clockwise (right), -1 counter (left) */
    uint32_t rotDue;
    bool     blinkOn;
    uint32_t blinkDue;
    /* parser */
    app_parse_t parse;
    uint8_t  pendingOp;            /* TOK_LIGHT / TOK_CLEAR / TOK_BLINK       */
    uint32_t parseDue;
    /* enrollment feedback */
    bool     enrolling;
    bool     okFlash, rejFlash;
    uint32_t okUntil, rejUntil;
    /* diagnostics */
    uint32_t noMatches;
    uint32_t ignored;
    uint32_t expired;
} app_sm_t;

void     AppSm_Init(app_sm_t *sm, uint32_t nowMs);
void     AppSm_Token(app_sm_t *sm, uint32_t token, uint32_t nowMs);
void     AppSm_Enroll(app_sm_t *sm, app_enroll_ev_t ev, uint32_t nowMs);
void     AppSm_Tick(app_sm_t *sm, uint32_t nowMs);          /* run due timers */
uint32_t AppSm_MsToNext(const app_sm_t *sm, uint32_t nowMs); /* UINT32_MAX = none */
uint32_t AppSm_Leds(const app_sm_t *sm);                     /* APP_LED_* bits  */
uint32_t AppSm_AllowedWords(const app_sm_t *sm);            /* for KWS mask    */

#endif /* APP_SM_H */
