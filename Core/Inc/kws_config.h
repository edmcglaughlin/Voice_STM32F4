/**
 * kws_config.h - tunables for the MFCC + DTW keyword spotter
 *
 * Everything time-based is in 10 ms frames (AUDIO_HOP = 160 samples @ 16 kHz).
 * Thresholds marked TUNE need adjusting on real hardware: turn on KWS_OnEvent
 * logging (see kws_app_example.c) and watch the costs it reports. The
 * defaults were calibrated on synthesized speech (espeak-ng) through this
 * exact code: same-word costs ~0.8-1.3, different words ~3.3-4, similar-
 * sounding unknown words ("lift" vs "left") ~2.0-2.6. Real voices vary more
 * between takes, so expect to raise KWS_ACCEPT_COST somewhat.
 *
 * Every value can be overridden with a compiler define (Keil: Options for
 * Target -> C/C++ -> Define), e.g. KWS_ACCEPT_COST=2.5f.
 */
#ifndef KWS_CONFIG_H
#define KWS_CONFIG_H

/* ---------------- vocabulary / storage ---------------------------------- */
#ifndef KWS_MAX_WORDS
#define KWS_MAX_WORDS            11U    /* tokens 0..KWS_MAX_WORDS-1            */
#endif
#ifndef KWS_DEFAULT_REPS
#define KWS_DEFAULT_REPS          4U    /* templates recorded per word          */
#endif
#ifndef KWS_STORE_MAX_RECORDS
#define KWS_STORE_MAX_RECORDS   128U    /* RAM index size (records in flash)    */
#endif

/* ---------------- features ---------------------------------------------- */
#ifndef KWS_NCOEF
#define KWS_NCOEF                12U    /* MFCC c1..c12 kept (c0 dropped)       */
#endif
#ifndef KWS_PREEMPH
#define KWS_PREEMPH            0.97f
#endif
#ifndef KWS_Q_SCALE
#define KWS_Q_SCALE           256.0f    /* templates stored as int16 = c * 256  */
#endif

/* ---------------- endpoint detection (frames = 10 ms) ------------------- */
#ifndef KWS_MAX_FRAMES
#define KWS_MAX_FRAMES          120U    /* 1.2 s: longest utterance kept        */
#endif
#ifndef KWS_MIN_ACTIVE_FRAMES
#define KWS_MIN_ACTIVE_FRAMES    15U    /* < 150 ms of speech = click, ignore   */
#endif
#ifndef KWS_CALIB_FRAMES
#define KWS_CALIB_FRAMES         30U    /* noise-floor calibration after reset  */
#endif
#ifndef KWS_ONSET_FRAMES
#define KWS_ONSET_FRAMES          3U    /* frames above START to declare speech */
#endif
#ifndef KWS_PREROLL_FRAMES
#define KWS_PREROLL_FRAMES        8U    /* history kept before onset (>= ONSET) */
#endif
#ifndef KWS_POSTROLL_FRAMES
#define KWS_POSTROLL_FRAMES       5U    /* kept after last loud frame           */
#endif
#ifndef KWS_HANGOVER_FRAMES
#define KWS_HANGOVER_FRAMES      25U    /* 250 ms quiet ends an utterance       */
#endif
#ifndef KWS_START_DB
#define KWS_START_DB            8.0f    /* TUNE: onset  = floor + START_DB      */
#endif
#ifndef KWS_END_DB
#define KWS_END_DB              4.0f    /* TUNE: active = floor + END_DB        */
#endif
#ifndef KWS_FLOOR_RISE
#define KWS_FLOOR_RISE        0.005f    /* noise floor follows up slowly (~2 s) */
#endif
#ifndef KWS_FLOOR_FALL
#define KWS_FLOOR_FALL        0.20f     /* ...and down quickly                  */
#endif

/* ---------------- DTW / decision ---------------------------------------- */
#ifndef KWS_BAND_PCT
#define KWS_BAND_PCT             20U    /* Sakoe-Chiba band, % of longer length */
#endif
#ifndef KWS_MAX_LEN_RATIO
#define KWS_MAX_LEN_RATIO       2.0f    /* skip templates > 2x longer/shorter   */
#endif
#ifndef KWS_ACCEPT_COST
// #define KWS_ACCEPT_COST         2.0f    /* TUNE: best avg frame distance        */
#define KWS_ACCEPT_COST         2.2f    /* TUNE: best avg frame distance        */
#endif
#ifndef KWS_MAX_RATIO
// #define KWS_MAX_RATIO          0.60f    /* TUNE: best/second-best word must be
                                          //  below this, else ambiguous           */
#define KWS_MAX_RATIO          0.90f    /* TUNE: best/second-best word must be
                                           below this, else ambiguous           */
#endif
#ifndef KWS_ENROLL_CONSIST_COST
#define KWS_ENROLL_CONSIST_COST 2.5f    /* TUNE: reject an enrollment take that
                                           is this far from the word's others   */
#endif
#ifndef KWS_ENROLL_TIMEOUT_MS
#define KWS_ENROLL_TIMEOUT_MS  15000U   /* give up enrolling after 15 s silence */
#endif

/* ---------------- flash (STM32F407, single bank 1 MB) ------------------- */
/* Two 128 KB sectors at the top of flash, used alternately so the store can
 * be compacted without losing data. Shrink IROM1 in Keil to 0xC0000 so the
 * linker never places code here. */
#ifndef KWS_FLASH_SECTOR_A
#define KWS_FLASH_SECTOR_A      FLASH_SECTOR_10
#endif
#ifndef KWS_FLASH_ADDR_A
#define KWS_FLASH_ADDR_A        0x080C0000UL
#endif
#ifndef KWS_FLASH_SECTOR_B
#define KWS_FLASH_SECTOR_B      FLASH_SECTOR_11
#endif
#ifndef KWS_FLASH_ADDR_B
#define KWS_FLASH_ADDR_B        0x080E0000UL
#endif
#ifndef KWS_FLASH_SECTOR_SIZE
#define KWS_FLASH_SECTOR_SIZE   0x20000UL
#endif

/* ---------------- RTOS -------------------------------------------------- */
#ifndef KWS_FEATURE_PRIO
#define KWS_FEATURE_PRIO        osPriorityAboveNormal
#endif
#ifndef KWS_RECOG_PRIO
#define KWS_RECOG_PRIO          osPriorityNormal
#endif
#ifndef KWS_FEATURE_STACK
#define KWS_FEATURE_STACK       1024U   /* bytes */
#endif
#ifndef KWS_RECOG_STACK
#define KWS_RECOG_STACK         2048U   /* bytes; KWS_OnEvent runs here         */
#endif

#if KWS_PREROLL_FRAMES < KWS_ONSET_FRAMES
#error "KWS_PREROLL_FRAMES must be >= KWS_ONSET_FRAMES"
#endif
#if ((KWS_NCOEF * 2U) % 4U) != 0
#error "a template frame must be a multiple of 4 bytes (use an even KWS_NCOEF)"
#endif

#endif /* KWS_CONFIG_H */
