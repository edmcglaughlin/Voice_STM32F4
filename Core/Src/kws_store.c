/**
 * kws_store.c - append-only template log in two flash sectors
 *
 * Sector layout (all fields 32-bit aligned):
 *
 *   +0   sect_hdr_t { magic, seq, paramHash, commit }
 *   +16  record, record, ...  then erased (0xFF) space
 *
 *   record = rec_hdr_t { state, word|nframes, check, reserved }
 *            + nframes * KWS_NCOEF int16 (always a multiple of 4 bytes)
 *
 * Flash bits can only go 1 -> 0 without an erase, which the format relies on:
 *   - a record's body is programmed first and its state word last, so a
 *     reset mid-write leaves state = 0xFFFFFFFF (ignored, skipped by length)
 *   - deleting a record programs its state word to 0
 *   - a sector only counts once its commit word is programmed, which happens
 *     after a format or after compaction has copied every record over
 *
 * Compaction copies the valid records into the other sector (seq + 1),
 * commits it, then erases the old one. If power fails before the erase, both
 * sectors are committed; Init keeps the higher seq and erases the other.
 *
 * paramHash covers the MFCC tables and feature settings: if you regenerate
 * the tables or change KWS_NCOEF / KWS_Q_SCALE, old templates are
 * meaningless and the store is reformatted at the next boot.
 */
#include <stddef.h>
#include <string.h>
#include "stm32f4xx_hal.h"
#include "mfcc_tables.h"
#include "kws_store.h"

#define SECT_MAGIC     0x3153574BUL     /* "KWS1" */
#define SECT_COMMIT    0x5A5AA5A5UL
#define REC_VALID      0xA55AC33CUL
#define REC_DELETED    0x00000000UL
#define ERASED32       0xFFFFFFFFUL
#define LAYOUT_VERSION 1U

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t paramHash;
    uint32_t commit;
} sect_hdr_t;

typedef struct {
    uint32_t state;
    uint16_t word;
    uint16_t nframes;
    uint32_t check;
    uint32_t reserved;
} rec_hdr_t;

static const uint32_t s_sectNum[2]  = { KWS_FLASH_SECTOR_A, KWS_FLASH_SECTOR_B };
static const uint32_t s_sectAddr[2] = { KWS_FLASH_ADDR_A,   KWS_FLASH_ADDR_B   };

static int       s_active = -1;
static uint32_t  s_seq;
static uint32_t  s_free;                       /* address of next record   */
static uint32_t  s_paramHash;

static kws_tpl_t s_index[KWS_STORE_MAX_RECORDS];
static uint32_t  s_indexAddr[KWS_STORE_MAX_RECORDS];
static uint32_t  s_count;

/* ------------------------------------------------------------------ */
/* helpers                                                             */
/* ------------------------------------------------------------------ */
static uint32_t fnv1a(uint32_t h, const void *p, uint32_t len)
{
    const uint8_t *b = (const uint8_t *)p;
    while (len--) {
        h ^= *b++;
        h *= 16777619UL;
    }
    return h;
}

static uint32_t rec_size(uint32_t nframes)
{
    return (uint32_t)sizeof(rec_hdr_t) +
           ((nframes * KWS_NCOEF * 2U + 3U) & ~3UL);
}

static uint32_t rec_check(uint16_t word, uint16_t nframes, const int16_t *data)
{
    uint32_t h = 2166136261UL;
    h = fnv1a(h, &word, sizeof(word));
    h = fnv1a(h, &nframes, sizeof(nframes));
    return fnv1a(h, data, (uint32_t)nframes * KWS_NCOEF * 2U);
}

static uint32_t compute_param_hash(void)
{
    const uint32_t cfg[] = {
        LAYOUT_VERSION, KWS_NCOEF, (uint32_t)KWS_Q_SCALE, KWS_MAX_FRAMES,
        (uint32_t)(KWS_PREEMPH * 1000.0f),
        MFCC_FS, MFCC_FFT_LEN, MFCC_FRAME_LEN, MFCC_NB_MEL, MFCC_NB_DCT
    };
    uint32_t h = 2166136261UL;
    h = fnv1a(h, cfg, sizeof(cfg));
    h = fnv1a(h, mfcc_window, sizeof(mfcc_window));
    h = fnv1a(h, mfcc_filter_pos, sizeof(mfcc_filter_pos));
    h = fnv1a(h, mfcc_filter_len, sizeof(mfcc_filter_len));
    h = fnv1a(h, mfcc_filter_coefs, sizeof(mfcc_filter_coefs));
    h = fnv1a(h, mfcc_dct_coefs, sizeof(mfcc_dct_coefs));
    return h;
}

static uint32_t sect_end(int s)
{
    return s_sectAddr[s] + KWS_FLASH_SECTOR_SIZE;
}

static const sect_hdr_t *sect_hdr(int s)
{
    return (const sect_hdr_t *)s_sectAddr[s];
}

static int sect_valid(int s)
{
    const sect_hdr_t *h = sect_hdr(s);
    return (h->magic == SECT_MAGIC) && (h->commit == SECT_COMMIT) &&
           (h->paramHash == s_paramHash);
}

static int sect_blank(int s)
{
    const uint32_t *p = (const uint32_t *)s_sectAddr[s];
    uint32_t i;
    for (i = 0; i < KWS_FLASH_SECTOR_SIZE / 4U; i++) {
        if (p[i] != ERASED32) {
            return 0;
        }
    }
    return 1;
}

/* ------------------------------------------------------------------ */
/* raw flash access                                                    */
/* ------------------------------------------------------------------ */
static void flash_begin(void)
{
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
}

static void flash_end(void)
{
    HAL_FLASH_Lock();
    /* The ART data cache may hold the old (erased) contents of what we just
     * programmed; flush it so reads see the new data. */
    __HAL_FLASH_DATA_CACHE_DISABLE();
    __HAL_FLASH_DATA_CACHE_RESET();
    __HAL_FLASH_DATA_CACHE_ENABLE();
}

static int flash_erase(int s)
{
    FLASH_EraseInitTypeDef e;
    uint32_t badSector = 0;
    HAL_StatusTypeDef st;

    memset(&e, 0, sizeof(e));
    e.TypeErase    = FLASH_TYPEERASE_SECTORS;
    e.Sector       = s_sectNum[s];
    e.NbSectors    = 1;
    e.VoltageRange = FLASH_VOLTAGE_RANGE_3;    /* 2.7-3.6 V: 32-bit parallelism */

    flash_begin();
    st = HAL_FLASHEx_Erase(&e, &badSector);
    flash_end();
    return (st == HAL_OK) ? KWS_STORE_OK : KWS_STORE_EFLASH;
}

/* Program 32-bit words, then read back and verify */
static int flash_write(uint32_t addr, const uint32_t *src, uint32_t nwords)
{
    uint32_t i;
    int rc = KWS_STORE_OK;

    flash_begin();
    for (i = 0; i < nwords; i++) {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + 4U * i,
                              (uint64_t)src[i]) != HAL_OK) {
            rc = KWS_STORE_EFLASH;
            break;
        }
    }
    flash_end();

    if (rc == KWS_STORE_OK) {
        for (i = 0; i < nwords; i++) {
            if (((const volatile uint32_t *)addr)[i] != src[i]) {
                return KWS_STORE_EFLASH;
            }
        }
    }
    return rc;
}

static int flash_write_word(uint32_t addr, uint32_t value)
{
    return flash_write(addr, &value, 1U);
}

/* ------------------------------------------------------------------ */
/* sector management                                                   */
/* ------------------------------------------------------------------ */

/* Rebuild the RAM index from the active sector */
static void scan(void)
{
    uint32_t addr = s_sectAddr[s_active] + sizeof(sect_hdr_t);
    const uint32_t end = sect_end(s_active);

    s_count = 0;
    s_free  = end;                                /* "full" unless found */

    while (addr + sizeof(rec_hdr_t) <= end) {
        const rec_hdr_t *r = (const rec_hdr_t *)addr;
        uint32_t size;

        if ((r->state == ERASED32) && (r->word == 0xFFFFU) && (r->nframes == 0xFFFFU)) {
            s_free = addr;                        /* first erased slot */
            break;
        }
        if ((r->nframes == 0U) || (r->nframes > KWS_MAX_FRAMES)) {
            break;                                /* corrupt: stop, treat as full */
        }
        size = rec_size(r->nframes);
        if (addr + size > end) {
            break;
        }
        if ((r->state == REC_VALID) && (s_count < KWS_STORE_MAX_RECORDS)) {
            const int16_t *data = (const int16_t *)(addr + sizeof(rec_hdr_t));
            if (rec_check(r->word, r->nframes, data) == r->check) {
                s_index[s_count].data    = data;
                s_index[s_count].word    = r->word;
                s_index[s_count].nframes = r->nframes;
                s_indexAddr[s_count]     = addr;
                s_count++;
            }
        }
        addr += size;                             /* skip deleted / incomplete */
    }
}

/* Erase sector s if needed and write its header. commit=0 leaves the commit
 * word erased (sector not yet valid). */
static int sect_format(int s, uint32_t seq, int commit)
{
    sect_hdr_t h;
    int rc;

    if (!sect_blank(s)) {
        rc = flash_erase(s);
        if (rc != KWS_STORE_OK) {
            return rc;
        }
    }
    h.magic     = SECT_MAGIC;
    h.seq       = seq;
    h.paramHash = s_paramHash;
    h.commit    = commit ? SECT_COMMIT : ERASED32;
    return flash_write(s_sectAddr[s], (const uint32_t *)&h, commit ? 4U : 3U);
}

/* Copy all valid records into the other sector and switch to it */
static int compact(void)
{
    const int dst = 1 - s_active;
    uint32_t addr = s_sectAddr[dst] + sizeof(sect_hdr_t);
    uint32_t i;
    int rc;

    rc = sect_format(dst, s_seq + 1U, 0);
    if (rc != KWS_STORE_OK) {
        return rc;
    }
    for (i = 0; i < s_count; i++) {
        const uint32_t *src  = (const uint32_t *)s_indexAddr[i];
        const uint32_t  size = rec_size(s_index[i].nframes);
        /* body (everything after the state word), then state */
        rc = flash_write(addr + 4U, src + 1, size / 4U - 1U);
        if (rc == KWS_STORE_OK) {
            rc = flash_write_word(addr, REC_VALID);
        }
        if (rc != KWS_STORE_OK) {
            return rc;                            /* old sector still intact */
        }
        addr += size;
    }
    rc = flash_write_word(s_sectAddr[dst] + offsetof(sect_hdr_t, commit), SECT_COMMIT);
    if (rc != KWS_STORE_OK) {
        return rc;
    }

    (void)flash_erase(s_active);                  /* stale now; retried at boot */
    s_active = dst;
    s_seq++;
    scan();
    return KWS_STORE_OK;
}

/* ------------------------------------------------------------------ */
/* public                                                              */
/* ------------------------------------------------------------------ */
int KwsStore_Init(void)
{
    int va, vb;

    s_paramHash = compute_param_hash();
    va = sect_valid(0);
    vb = sect_valid(1);

    if (va && vb) {
        /* interrupted compaction: newer one wins */
        int newer = ((int32_t)(sect_hdr(1)->seq - sect_hdr(0)->seq) > 0) ? 1 : 0;
        (void)flash_erase(1 - newer);
        s_active = newer;
    } else if (va || vb) {
        s_active = va ? 0 : 1;
    } else {
        /* nothing usable (blank, corrupt, or MFCC settings changed) */
        int rc;
        if (!sect_blank(1)) {
            (void)flash_erase(1);
        }
        rc = sect_format(0, 1U, 1);
        if (rc != KWS_STORE_OK) {
            s_active = -1;
            return rc;
        }
        s_active = 0;
        s_seq = 1U;
        scan();
        return 1;
    }

    s_seq = sect_hdr(s_active)->seq;
    scan();
    return KWS_STORE_OK;
}

const kws_tpl_t *KwsStore_List(uint32_t *count)
{
    *count = (s_active >= 0) ? s_count : 0U;
    return s_index;
}

uint32_t KwsStore_WordCount(uint16_t word)
{
    uint32_t i, n = 0;
    for (i = 0; i < s_count; i++) {
        if (s_index[i].word == word) {
            n++;
        }
    }
    return n;
}

uint32_t KwsStore_FreeBytes(void)
{
    return (s_active >= 0) ? (sect_end(s_active) - s_free) : 0U;
}

int KwsStore_Append(uint16_t word, const int16_t *data, uint16_t nframes)
{
    rec_hdr_t h;
    uint32_t size, addr;
    int rc;

    if ((s_active < 0) || (word >= KWS_MAX_WORDS) || (nframes == 0U) ||
        (nframes > KWS_MAX_FRAMES) || (((uint32_t)data & 3U) != 0U)) {
        return KWS_STORE_EARG;
    }
    if (s_count >= KWS_STORE_MAX_RECORDS) {
        return KWS_STORE_EINDEX;
    }

    size = rec_size(nframes);
    if (s_free + size > sect_end(s_active)) {
        rc = compact();
        if (rc != KWS_STORE_OK) {
            return rc;
        }
        if (s_free + size > sect_end(s_active)) {
            return KWS_STORE_EFULL;
        }
    }

    h.state    = ERASED32;                        /* programmed last */
    h.word     = word;
    h.nframes  = nframes;
    h.check    = rec_check(word, nframes, data);
    h.reserved = ERASED32;

    addr = s_free;
    rc = flash_write(addr + 4U, &((const uint32_t *)&h)[1], 3U);
    if (rc == KWS_STORE_OK) {
        rc = flash_write(addr + sizeof(rec_hdr_t), (const uint32_t *)data,
                         (size - sizeof(rec_hdr_t)) / 4U);
    }
    if (rc == KWS_STORE_OK) {
        rc = flash_write_word(addr, REC_VALID);
    }
    scan();                       /* picks up the record, or skips a bad one */
    return rc;
}

int KwsStore_DeleteWord(uint16_t word)
{
    uint32_t i;
    int rc = KWS_STORE_OK;

    if (s_active < 0) {
        return KWS_STORE_EARG;
    }
    for (i = 0; i < s_count; i++) {
        if (s_index[i].word == word) {
            if (flash_write_word(s_indexAddr[i], REC_DELETED) != KWS_STORE_OK) {
                rc = KWS_STORE_EFLASH;
            }
        }
    }
    scan();
    return rc;
}

int KwsStore_EraseAll(void)
{
    int rc;
    int s = (s_active >= 0) ? s_active : 0;

    rc = sect_format(s, s_seq + 1U, 1);
    if (rc != KWS_STORE_OK) {
        s_active = -1;
        return rc;
    }
    s_active = s;
    s_seq++;
    scan();
    return KWS_STORE_OK;
}
