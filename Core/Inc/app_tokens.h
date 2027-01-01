/**
 * app_tokens.h - vocabulary of the LED command grammar
 *
 *   <syntax>    ::= <command> | <command> <syntax>
 *   <command>   ::= <operation> <color> | "rotate" <direction>
 *   <operation> ::= "light" | "clear" | "blink"
 *   <color>     ::= "red" | "green" | "blue" | "orange" | "all"
 *   <direction> ::= "right" | "left"
 *
 * Token = KWS word index = enrollment order. The button enrolls words in
 * this order (0 first), so the numbers here must match what you say.
 */
#ifndef APP_TOKENS_H
#define APP_TOKENS_H

typedef enum {
    TOK_LIGHT  = 0,
    TOK_CLEAR  = 1,
    TOK_BLINK  = 2,
    TOK_RED    = 3,
    TOK_GREEN  = 4,
    TOK_BLUE   = 5,
    TOK_ORANGE = 6,
    TOK_ALL    = 7,
    TOK_ROTATE = 8,
    TOK_RIGHT  = 9,
    TOK_LEFT   = 10,
    TOK_COUNT  = 11            /* number of keywords to enroll */
} app_token_t;

#define TOK_BIT(t)          (1UL << (t))

#define TOK_MASK_STARTERS   (TOK_BIT(TOK_LIGHT) | TOK_BIT(TOK_CLEAR) | \
                             TOK_BIT(TOK_BLINK) | TOK_BIT(TOK_ROTATE))
#define TOK_MASK_COLORS     (TOK_BIT(TOK_RED) | TOK_BIT(TOK_GREEN) | \
                             TOK_BIT(TOK_BLUE) | TOK_BIT(TOK_ORANGE) | \
                             TOK_BIT(TOK_ALL))
#define TOK_MASK_DIRS       (TOK_BIT(TOK_RIGHT) | TOK_BIT(TOK_LEFT))

#define TOK_IS_OPERATION(t) (((t) == TOK_LIGHT) || ((t) == TOK_CLEAR) || ((t) == TOK_BLINK))
#define TOK_IS_COLOR(t)     (((t) >= TOK_RED) && ((t) <= TOK_ALL))
#define TOK_IS_DIRECTION(t) (((t) == TOK_RIGHT) || ((t) == TOK_LEFT))

#endif /* APP_TOKENS_H */
