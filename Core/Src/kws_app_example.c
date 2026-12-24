/**
 * kws_app_example.c - example wiring for the keyword spotter on STM32F4-DISC1
 *
 * Shows: the token queue, a placeholder state-machine thread (replace with
 * the real one later), LED feedback through KWS_OnEvent, and a simple
 * enrollment UI on the blue user button (PA0).
 *
 *   short press  (< 1 s)  enroll the next word: 0, 1, 2, ... APP_NUM_WORDS-1,
 *                         then wraps. Say the word KWS_DEFAULT_REPS times,
 *                         pausing ~0.5 s between takes.
 *   long press   (> 3 s)  erase all templates
 *
 * LEDs:
 *   orange PD13  on while enrolling
 *   blue   PD15  short flash = take accepted / word recognized
 *   red    PD14  short flash = take rejected / not recognized
 *   green  PD12  flashes in the placeholder state machine on each token
 *
 * main.c (after HAL_Init and SystemClock_Config):
 *     osKernelInitialize();
 *     App_Init();
 *     osKernelStart();
 *
 * Define APP_LOG 1 if printf is retargeted (ITM/SWO or UART): every match
 * and rejection prints its DTW costs, which is how you tune
 * KWS_ACCEPT_COST / KWS_MAX_RATIO / KWS_ENROLL_CONSIST_COST.
 */
#include <stdio.h>
#include "stm32f4xx_hal.h"
#include "cmsis_os2.h"
#include "kws.h"

#ifndef APP_LOG
#define APP_LOG 0
#endif
#ifndef APP_LOG2
#define APP_LOG2 1
#endif

#define APP_NUM_WORDS   11U

#define LED_GREEN   GPIO_PIN_12
#define LED_ORANGE  GPIO_PIN_13
#define LED_RED     GPIO_PIN_14
#define LED_BLUE    GPIO_PIN_15

static osMessageQueueId_t s_tokenQ;
static osTimerId_t        s_redTimer, s_blueTimer, s_greenTimer;

char Labels[11][10] = { "light", "clear", "blink", "red", "green", "blue",
"orange", "all", "rotate", "right", "left" };

/* ------------------------------------------------------------------ */
/* LEDs                                                                */
/* ------------------------------------------------------------------ */
static void led_off_cb(void *arg)
{
    HAL_GPIO_WritePin(GPIOD, (uint16_t)(uintptr_t)arg, GPIO_PIN_RESET);
}

static void led_flash(osTimerId_t t, uint16_t pin, uint32_t ms)
{
    HAL_GPIO_WritePin(GPIOD, pin, GPIO_PIN_SET);
    (void)osTimerStart(t, (ms * osKernelGetTickFreq()) / 1000U);
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    g.Pin   = LED_GREEN | LED_ORANGE | LED_RED | LED_BLUE;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &g);

    g.Pin  = GPIO_PIN_0;                 /* user button, active high */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL;                /* board has a pull-down     */
    HAL_GPIO_Init(GPIOA, &g);
}

/* ------------------------------------------------------------------ */
/* KWS status hook (runs in the KWS recognizer thread: keep it short)  */
/* ------------------------------------------------------------------ */
void KWS_OnEvent(const kws_event_t *ev)
{
    switch (ev->type) {
    case KWS_EV_ENROLL_START:
    case KWS_EV_ENROLL_RESTART:
        HAL_GPIO_WritePin(GPIOD, LED_ORANGE, GPIO_PIN_SET);
        break;
    case KWS_EV_ENROLL_DONE:
    case KWS_EV_ENROLL_CANCELLED:
		case KWS_EV_ERASED:
        HAL_GPIO_WritePin(GPIOD, LED_ORANGE, GPIO_PIN_RESET);
        break;
    case KWS_EV_ENROLL_TAKE_OK:
    case KWS_EV_MATCH:
        led_flash(s_blueTimer, LED_BLUE, 150U);
        break;
    case KWS_EV_ENROLL_TAKE_REJECTED:
    case KWS_EV_NO_MATCH:
    case KWS_EV_TOKEN_DROPPED:
    case KWS_EV_STORE_ERROR:
        led_flash(s_redTimer, LED_RED, 300U);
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
        printf("enroll word %d: say it %lu times\n", ev->word, (unsigned long)ev->takes);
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
			printf("%s: best %d: %s (%.2f) second %d: %s (%.2f) reason %d, %lu frames\n",
               (ev->type == KWS_EV_MATCH) ? "MATCH" :
               (ev->type == KWS_EV_NO_MATCH) ? "no match" : "DROPPED",
               ev->word, Labels[ev->word], (double)ev->cost, ev->secondWord, Labels[ev->secondWord],  
								 (double)ev->secondCost,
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
/* placeholder state machine: replace with the real one                */
/* ------------------------------------------------------------------ */
static void state_machine_thread(void *arg)
{
    kws_token_t tok;
    (void)arg;

    for (;;) {
        if (osMessageQueueGet(s_tokenQ, &tok, NULL, osWaitForever) == osOK) {
            /* TODO: feed tok into the real state machine */
            led_flash(s_greenTimer, LED_GREEN, 400U);
#if APP_LOG2
					printf("state machine got token %lu: %s\n", (unsigned long)tok, Labels[(int) tok]);
#endif
        }
    }
}

/* ------------------------------------------------------------------ */
/* button UI for enrollment                                            */
/* ------------------------------------------------------------------ */
static void button_thread(void *arg)
{
    uint16_t nextWord = 0U;
    uint32_t heldMs = 0U;
    (void)arg;

    for (;;) {
        osDelay((20U * osKernelGetTickFreq()) / 1000U);

        if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) {
            heldMs += 20U;
            if (heldMs == 3000U) {               /* long press: act while held */
                (void)KWS_EraseAll();
                nextWord = 0U;
            }
        } else {
            if ((heldMs >= 40U) && (heldMs < 1000U)) {   /* debounced short press */
                (void)KWS_Enroll(nextWord, 0U, true);
                nextWord = (uint16_t)((nextWord + 1U) % APP_NUM_WORDS);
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
    static const osThreadAttr_t smAttr  = { .name = "StateMachine", .stack_size = 1024U,
                                            .priority = osPriorityNormal };
    static const osThreadAttr_t btnAttr = { .name = "Button", .stack_size = 512U,
                                            .priority = osPriorityBelowNormal };

    gpio_init();

    s_redTimer   = osTimerNew(led_off_cb, osTimerOnce, (void *)(uintptr_t)LED_RED, NULL);
    s_blueTimer  = osTimerNew(led_off_cb, osTimerOnce, (void *)(uintptr_t)LED_BLUE, NULL);
    s_greenTimer = osTimerNew(led_off_cb, osTimerOnce, (void *)(uintptr_t)LED_GREEN, NULL);

    s_tokenQ = osMessageQueueNew(8U, sizeof(kws_token_t), NULL);
    if (s_tokenQ == NULL) {
        return -1;
    }
    if (KWS_Init(s_tokenQ) != KWS_OK) {
        return -2;
    }
    if ((osThreadNew(state_machine_thread, NULL, &smAttr) == NULL) ||
        (osThreadNew(button_thread, NULL, &btnAttr) == NULL)) {
        return -3;
    }
    return 0;
}
