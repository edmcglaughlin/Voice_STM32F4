/**
 * app.c - LED command application for STM32F4-DISC1 (replaces kws_app_example.c)
 *
 * Threads:
 *   "AppSM"   owns the four LEDs. Runs app_sm.c: parses KWS tokens against
 *             the grammar, runs blink/rotate timers, shows enrollment
 *             feedback, and tells KWS which words are valid next.
 *   "Button"  enrollment UI on the blue user button (PA0):
 *               short press  - not enrolling: enroll the next word
 *                              (light, clear, blink, red, ... left in token order)
 *                            - enrolling: cancel; the next press redoes
 *                              the same word
 *               hold 3 s     - erase all templates, next word = 0 (light)
 *
 * KWS_OnEvent (recognizer thread) never touches the LEDs: it forwards
 * enrollment events to AppSM through the same queue as the tokens, so the
 * LEDs have a single owner.
 *
 * main.c (after HAL_Init and SystemClock_Config):
 *     osKernelInitialize();
 *     App_Init();
 *     osKernelStart();
 *
 * APP_LOG 1 prints tokens, parser actions and KWS costs (printf must be
 * retargeted to ITM/SWO or a UART).
 */
#include <stdio.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "kws.h"
#include "app_tokens.h"
#include "app_sm.h"

#ifndef APP_LOG
#define APP_LOG 0
#endif

#if APP_TOKEN_NO_MATCH != KWS_TOKEN_NO_MATCH
#error "APP_TOKEN_NO_MATCH must equal KWS_TOKEN_NO_MATCH"
#endif
#if TOK_COUNT > KWS_MAX_WORDS
#error "vocabulary larger than KWS_MAX_WORDS"
#endif

/* Messages in the AppSM queue (all uint32_t, = sizeof(kws_token_t)):
 *   0 .. TOK_COUNT-1     word tokens from KWS
 *   KWS_TOKEN_NO_MATCH   utterance not accepted
 *   APP_MSG_ENROLL + ev  enrollment feedback (app_enroll_ev_t)          */
#define APP_MSG_ENROLL   0x200U
#define APP_Q_LEN        16U

#define PIN_GREEN   GPIO_PIN_12
#define PIN_ORANGE  GPIO_PIN_13
#define PIN_RED     GPIO_PIN_14
#define PIN_BLUE    GPIO_PIN_15

static osMessageQueueId_t s_appQ;
static volatile bool      s_enrolling;
static volatile uint16_t  s_nextWord;

#if APP_LOG
static const char *const s_names[TOK_COUNT] = {
    "light", "clear", "blink", "red", "green", "blue", "orange", "all",
    "rotate", "right", "left"
};
#endif

/* ------------------------------------------------------------------ */
/* time / LEDs                                                         */
/* ------------------------------------------------------------------ */
static uint32_t now_ms(void)
{
    uint32_t f = osKernelGetTickFreq();
    uint32_t t = osKernelGetTickCount();
    return (f == 1000U) ? t : (uint32_t)(((uint64_t)t * 1000U) / f);
}

static uint32_t ms_to_ticks(uint32_t ms)
{
    uint32_t f = osKernelGetTickFreq();
    return (uint32_t)(((uint64_t)ms * f + 999U) / 1000U);   /* round up */
}

static void leds_write(uint32_t bits)
{
    HAL_GPIO_WritePin(GPIOD, PIN_RED,    (bits & APP_LED_RED)    ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, PIN_GREEN,  (bits & APP_LED_GREEN)  ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, PIN_BLUE,   (bits & APP_LED_BLUE)   ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOD, PIN_ORANGE, (bits & APP_LED_ORANGE) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    g.Pin   = PIN_GREEN | PIN_ORANGE | PIN_RED | PIN_BLUE;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &g);
    leds_write(0U);

    g.Pin  = GPIO_PIN_0;                 /* user button, active high */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL;                /* board has a pull-down     */
    HAL_GPIO_Init(GPIOA, &g);
}

/* ------------------------------------------------------------------ */
/* state machine thread                                                */
/* ------------------------------------------------------------------ */
static void app_sm_thread(void *arg)
{
    static app_sm_t sm;
    uint32_t msg;
    (void)arg;

    AppSm_Init(&sm, now_ms());
    KWS_SetAllowedWords(AppSm_AllowedWords(&sm));
    leds_write(AppSm_Leds(&sm));

    for (;;) {
        uint32_t ms = AppSm_MsToNext(&sm, now_ms());
        uint32_t timeout = (ms == UINT32_MAX) ? osWaitForever : ms_to_ticks(ms);
        osStatus_t st = osMessageQueueGet(s_appQ, &msg, NULL, timeout);
        uint32_t now = now_ms();

        if (st == osOK) {
            if (msg >= APP_MSG_ENROLL) {
                AppSm_Enroll(&sm, (app_enroll_ev_t)(msg - APP_MSG_ENROLL), now);
            } else {
#if APP_LOG
                uint32_t ignoredBefore = sm.ignored;
                if (msg < TOK_COUNT) {
                    printf("token %lu '%s'\n", (unsigned long)msg, s_names[msg]);
                } else {
                    printf("token: no match\n");
                }
#endif
                AppSm_Token(&sm, msg, now);
#if APP_LOG
                if (sm.ignored != ignoredBefore) {
                    printf("  (ignored: out of place)\n");
                }
#endif
            }
        }

        AppSm_Tick(&sm, now);
        KWS_SetAllowedWords(AppSm_AllowedWords(&sm));
        leds_write(AppSm_Leds(&sm));
    }
}

/* ------------------------------------------------------------------ */
/* KWS status hook: runs in the KWS recognizer thread                  */
/* ------------------------------------------------------------------ */
static void post_enroll(app_enroll_ev_t ev)
{
    uint32_t msg = APP_MSG_ENROLL + (uint32_t)ev;
    (void)osMessageQueuePut(s_appQ, &msg, 0U, 0U);
}

void KWS_OnEvent(const kws_event_t *ev)
{
    switch (ev->type) {
    case KWS_EV_ENROLL_START:
        s_enrolling = true;
        post_enroll(APP_ENROLL_START);
        break;
    case KWS_EV_ENROLL_TAKE_OK:
        post_enroll(APP_ENROLL_TAKE_OK);
        break;
    case KWS_EV_ENROLL_TAKE_REJECTED:
        post_enroll(APP_ENROLL_TAKE_REJECTED);
        break;
    case KWS_EV_ENROLL_DONE:
        s_nextWord  = (uint16_t)((ev->word + 1) % (int)TOK_COUNT);
        s_enrolling = false;
        post_enroll(APP_ENROLL_END);
        break;
    case KWS_EV_ENROLL_CANCELLED:        /* also after a store error */
        s_enrolling = false;
        post_enroll(APP_ENROLL_END);
        break;
    case KWS_EV_ERASED:                  /* erase also ends an enrollment */
        s_nextWord  = 0U;
        s_enrolling = false;
        post_enroll(APP_ENROLL_END);
        break;
    default:
        break;
    }

#if APP_LOG
    switch (ev->type) {
    case KWS_EV_READY:
        printf("KWS ready, %lu templates\n", (unsigned long)ev->take);
        break;
    case KWS_EV_STORE_FORMATTED:
        printf("KWS store formatted\n");
        break;
    case KWS_EV_ENROLL_START:
        printf("enroll word %d '%s': say it %lu times\n", ev->word,
               (ev->word >= 0 && ev->word < (int)TOK_COUNT) ? s_names[ev->word] : "?",
               (unsigned long)ev->takes);
        break;
    case KWS_EV_ENROLL_TAKE_OK:
        printf("  take %lu ok (%lu frames, cost to others %.2f)\n",
               (unsigned long)ev->take, (unsigned long)ev->nframes, (double)ev->cost);
        break;
    case KWS_EV_ENROLL_TAKE_REJECTED:
        printf("  take rejected: reason %d, cost %.2f\n", ev->detail, (double)ev->cost);
        break;
    case KWS_EV_ENROLL_RESTART:
        printf("  inconsistent takes, starting word %d over\n", ev->word);
        break;
    case KWS_EV_ENROLL_DONE:
        printf("enroll word %d done\n", ev->word);
        break;
    case KWS_EV_ENROLL_CANCELLED:
        printf("enroll cancelled\n");
        break;
    case KWS_EV_MATCH:
    case KWS_EV_NO_MATCH:
    case KWS_EV_TOKEN_DROPPED:
        printf("%s: best %d (%.2f) second %d (%.2f) reason %d, %lu frames\n",
               (ev->type == KWS_EV_MATCH) ? "MATCH" :
               (ev->type == KWS_EV_NO_MATCH) ? "no match" : "DROPPED",
               ev->word, (double)ev->cost, ev->secondWord, (double)ev->secondCost,
               ev->detail, (unsigned long)ev->nframes);
        break;
    case KWS_EV_ERASED:
        printf("all templates erased\n");
        break;
    case KWS_EV_STORE_ERROR:
        printf("store error %d\n", ev->detail);
        break;
    default:
        break;
    }
#endif
}

/* ------------------------------------------------------------------ */
/* button UI for enrollment                                            */
/* ------------------------------------------------------------------ */
static void button_thread(void *arg)
{
    uint32_t heldMs = 0U;
    (void)arg;

    for (;;) {
        osDelay(ms_to_ticks(20U));

        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) {
            heldMs += 20U;
            if (heldMs == 3000U) {                       /* long press */
                (void)KWS_EraseAll();
            }
        } else {
            if ((heldMs >= 40U) && (heldMs < 1000U)) {   /* debounced short press */
                if (s_enrolling) {
                    (void)KWS_Cancel();
                } else {
                    (void)KWS_Enroll(s_nextWord, 0U, true);
                }
            }
            heldMs = 0U;
        }
    }
}

/* ------------------------------------------------------------------ */
/* init: call between osKernelInitialize() and osKernelStart()         */
/* ------------------------------------------------------------------ */
int App_Init(void)
{
    static const osThreadAttr_t smAttr  = { .name = "AppSM", .stack_size = 1024U,
                                            .priority = osPriorityNormal };
    static const osThreadAttr_t btnAttr = { .name = "Button", .stack_size = 512U,
                                            .priority = osPriorityBelowNormal };

    gpio_init();
    s_nextWord  = 0U;
    s_enrolling = false;

    s_appQ = osMessageQueueNew(APP_Q_LEN, sizeof(kws_token_t), NULL);
    if (s_appQ == NULL) {
        return -1;
    }
    if (KWS_Init(s_appQ) != KWS_OK) {
        return -2;
    }
    /* idle grammar from the first utterance on */
    KWS_SetAllowedWords(TOK_MASK_STARTERS);

    if ((osThreadNew(app_sm_thread, NULL, &smAttr) == NULL) ||
        (osThreadNew(button_thread, NULL, &btnAttr) == NULL)) {
        return -3;
    }
    return 0;
}
