/**
 * kws_store.h - enrollment templates in internal flash
 *
 * Two 128 KB sectors (see kws_config.h) hold an append-only log of template
 * records. Templates are read straight out of flash (memory-mapped), so RAM
 * holds only a small index.
 *
 * Flash programming/erase stalls the CPU (single-bank F407: no code can be
 * fetched while it runs): programming a template takes a few ms, erasing a
 * sector 1-2 s. Audio captured meanwhile is lost; kws.c restarts endpoint
 * detection after every store operation.
 *
 * Not thread-safe: call only from one thread (the recognizer thread).
 */
#ifndef KWS_STORE_H
#define KWS_STORE_H

#include <stdint.h>
#include "kws_config.h"
#include "kws_match.h"

#define KWS_STORE_OK        0
#define KWS_STORE_EFLASH  (-1)    /* HAL flash operation failed         */
#define KWS_STORE_EFULL   (-2)    /* no room even after compaction      */
#define KWS_STORE_EINDEX  (-3)    /* RAM index full                     */
#define KWS_STORE_EARG    (-4)

/* Find the active sector, or format if none is valid / settings changed.
 * Returns KWS_STORE_OK, or 1 if the store was (re)formatted (empty). */
int  KwsStore_Init(void);

/* Index of valid templates, valid until the next store call */
const kws_tpl_t *KwsStore_List(uint32_t *count);

uint32_t KwsStore_WordCount(uint16_t word);     /* templates for a word */
uint32_t KwsStore_FreeBytes(void);

/* Append one template (data in RAM: nframes * KWS_NCOEF int16, 4-byte aligned).
 * Compacts into the other sector automatically when the active one is full. */
int  KwsStore_Append(uint16_t word, const int16_t *data, uint16_t nframes);

int  KwsStore_DeleteWord(uint16_t word);        /* marks records deleted */
int  KwsStore_EraseAll(void);

#endif /* KWS_STORE_H */
