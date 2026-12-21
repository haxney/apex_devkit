/*
 * flog_ring.h — where the flight log's bytes go in flash: a ring of erase
 * sectors that overwrites the oldest data once it is full, so a board left
 * recording never stops and always holds the latest flights.
 *
 * Pure C, no HAL: the firmware (dev_flog.c) hands it the H5 flash operations,
 * the PC test harness (tools/flog_ring_host.c) a simulated flash with power
 * cuts and ECC failures, so the ring that flies is the ring that is tested.
 *
 * Layout. Every sector in use starts with a header quad-word
 *
 *   07 'F' 'L' 'S' seq:u32 ~seq:u32 tag:u16 00 00
 *
 * where seq counts up by one per sector opened, tag is the caller's (the
 * flight log's session number when the sector opened, so numbering carries on
 * after the BOOT records it came from are written over), and the rest of the sector is
 * the record stream (flog_enc.h) in 16-byte quad-words. The stream read back
 * is the sectors with a valid header in seq order, headers left out; the
 * sector with the highest seq is the head (where writing continues).
 *
 * Erase ahead: opening sector k starts erasing sector k+1, so the oldest data
 * goes a whole sector before it would be written over and the erase never
 * waits on the writer. The H5 cannot program a bank while it erases it, so
 * quad-words queue in RAM (FLOG_RING_FIFO) until the erase is done; the main
 * loop drains them (flog_ring_service).
 *
 * Power cuts. A header is written before anything else in its sector, so a
 * sector without a valid one is never read: a sector cut mid-erase is junk
 * until it is erased again on its turn. Writing resumes one erased
 * quad-word past the last written one (the gap the decoder sees as "erased",
 * so a record cut short never runs into the next session's).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef FLOG_RING_H
#define FLOG_RING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FLOG_QW              16u
#define FLOG_RING_MAX_SECTORS 32u
#define FLOG_RING_FIFO       128u /* quad-words queued while a sector erases (2 KB) */
#define FLOG_REC_SECTOR      0x07u

enum { FLOG_ERASE_BUSY = 0, FLOG_ERASE_OK = 1, FLOG_ERASE_FAILED = 2 };

typedef struct {
  /* Offsets are bytes from the start of the log area. read: false if the
   * quad-word fails ECC (out is then undefined). program: false on error. */
  bool (*read)(void* user, uint32_t off, uint8_t out[FLOG_QW]);
  bool (*program)(void* user, uint32_t off, const uint8_t q[FLOG_QW]);
  void (*erase_start)(void* user, uint32_t sector);
  /* FLOG_ERASE_*; with wait, returns only once the erase is over. */
  int (*erase_poll)(void* user, bool wait);
} flog_flash_ops_t;

typedef struct {
  const flog_flash_ops_t* ops;
  void* user;
  uint32_t sec_size;
  uint32_t n_sec;

  uint32_t seq[FLOG_RING_MAX_SECTORS]; /* header seq; 0 = no data (erased or junk) */
  uint32_t clean;                      /* bit per sector known to be erased */
  int32_t erasing;                     /* sector being erased, -1 = none */
  uint32_t wr;                         /* offset of the next quad-word slot */
  bool gap_pending;                    /* skip one quad-word before the next write */
  uint32_t next_seq;
  uint16_t tag;                        /* goes in the next header written */
  uint16_t max_tag;                    /* highest tag in a readable header (scan) */

  uint8_t fifo[FLOG_RING_FIFO][FLOG_QW];
  uint32_t fifo_head, fifo_n;

  /* What happened (status / tests). */
  bool failed;             /* an erase failed: recording stopped */
  bool prog_err;           /* a program failed (that quad-word is lost) */
  bool wrapped;            /* the oldest data has been written over */
  uint32_t bad_qw;         /* quad-words in readable sectors that fail ECC (at scan) */
  uint32_t erases;         /* sector erases started this boot */
  uint32_t overwritten;    /* of those, sectors that held data */
} flog_ring_t;

void flog_ring_init(flog_ring_t* r, const flog_flash_ops_t* ops, void* user, uint32_t n_sec,
                    uint32_t sec_size);

/* At boot: find the head and the oldest data. Erases nothing unless the
 * sector after the head is not clean (an erase cut by a power loss). */
void flog_ring_scan(flog_ring_t* r);

/* Queue one quad-word of stream. Waits for the flash only if the queue is
 * full. */
void flog_ring_push(flog_ring_t* r, const uint8_t q[FLOG_QW]);

/* Move queued quad-words into flash; with wait, until the queue is empty and
 * no erase is running. */
void flog_ring_service(flog_ring_t* r, bool wait);

/* Erase every sector (blocking) and start empty. false if an erase failed. */
bool flog_ring_erase_all(flog_ring_t* r);

/* The stream as it reads back, oldest first: calls fn for each run of flash
 * (offset, length). Queued quad-words are not included: service(wait) first.
 * Returns the total length. */
typedef void (*flog_seg_fn)(void* user, uint32_t off, uint32_t len);
uint32_t flog_ring_segments(const flog_ring_t* r, flog_seg_fn fn, void* user);

/* Stream bytes the ring holds when it is full (one sector is always kept
 * erased ahead, and each sector loses one quad-word to its header). */
uint32_t flog_ring_capacity(const flog_ring_t* r);

#ifdef __cplusplus
}
#endif

#endif /* FLOG_RING_H */
