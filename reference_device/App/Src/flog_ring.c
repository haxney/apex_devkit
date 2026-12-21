/*
 * flog_ring.c — the flight log's flash ring (see flog_ring.h).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "flog_ring.h"

#include <string.h>

#define S(r) ((r)->sec_size)
#define SIZE(r) ((r)->n_sec * (r)->sec_size)
#define BIT(k) (1u << (k))

void flog_ring_init(flog_ring_t* r, const flog_flash_ops_t* ops, void* user, uint32_t n_sec,
                    uint32_t sec_size)
{
  memset(r, 0, sizeof *r);
  r->ops = ops;
  r->user = user;
  r->n_sec = n_sec > FLOG_RING_MAX_SECTORS ? FLOG_RING_MAX_SECTORS : n_sec;
  r->sec_size = sec_size;
  r->erasing = -1;
  r->next_seq = 1;
}

static bool is_erased(const uint8_t q[FLOG_QW])
{
  for (unsigned i = 0; i < FLOG_QW; i++)
    if (q[i] != 0xFFu) return false;
  return true;
}

static uint32_t rd32(const uint8_t* p)
{
  return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void wr32(uint8_t* p, uint32_t v)
{
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}

/* The header's seq, or 0 if the quad-word is not a valid header. */
static uint32_t header_seq(const uint8_t q[FLOG_QW])
{
  if (q[0] != FLOG_REC_SECTOR || q[1] != 'F' || q[2] != 'L' || q[3] != 'S') return 0;
  uint32_t seq = rd32(&q[4]);
  if (seq == 0 || seq == 0xFFFFFFFFu || rd32(&q[8]) != ~seq) return 0;
  return seq;
}

/* ------------------------------------------------------------------ */
/* Erase                                                               */
/* ------------------------------------------------------------------ */

/* Finish the running erase if it is over (or wait for it). true = none running. */
static bool erase_done(flog_ring_t* r, bool wait)
{
  if (r->erasing < 0) return true;
  int e = r->ops->erase_poll(r->user, wait);
  if (e == FLOG_ERASE_BUSY) return false;
  if (e == FLOG_ERASE_OK) r->clean |= BIT(r->erasing);
  else r->failed = true;
  r->erasing = -1;
  return true;
}

static void erase_start(flog_ring_t* r, uint32_t k)
{
  (void)erase_done(r, true);
  if (r->seq[k]) {
    r->overwritten++;
    r->wrapped = true;
  }
  r->seq[k] = 0; /* not readable from here on */
  r->clean &= ~BIT(k);
  r->erases++;
  r->erasing = (int32_t)k;
  r->ops->erase_start(r->user, k);
}

/* ------------------------------------------------------------------ */
/* Boot scan                                                           */
/* ------------------------------------------------------------------ */

void flog_ring_scan(flog_ring_t* r)
{
  uint8_t q[FLOG_QW];
  r->clean = 0;
  r->erasing = -1;
  r->fifo_head = r->fifo_n = 0;
  r->gap_pending = false;
  r->bad_qw = 0;
  r->wrapped = false;
  r->max_tag = 0;
  int32_t head = -1;
  uint32_t lo = 0;
  for (uint32_t k = 0; k < r->n_sec; k++) {
    uint32_t base = k * S(r);
    r->seq[k] = r->ops->read(r->user, base, q) ? header_seq(q) : 0;
    if (r->seq[k]) {
      uint16_t tag = (uint16_t)(q[12] | q[13] << 8);
      if (tag > r->max_tag) r->max_tag = tag;
      if (head < 0 || r->seq[k] > r->seq[head]) head = (int32_t)k;
      if (lo == 0 || r->seq[k] < lo) lo = r->seq[k];
      for (uint32_t off = FLOG_QW; off < S(r); off += FLOG_QW)
        if (!r->ops->read(r->user, base + off, q)) r->bad_qw++;
      continue;
    }
    bool clean = true;
    for (uint32_t off = 0; off < S(r) && clean; off += FLOG_QW)
      clean = r->ops->read(r->user, base + off, q) && is_erased(q);
    if (clean) r->clean |= BIT(k);
  }
  if (head < 0) { /* empty (or nothing readable): start at sector 0 */
    r->wr = 0;
    r->next_seq = 1;
    return;
  }
  r->next_seq = r->seq[head] + 1u;
  r->wrapped = lo > 1u; /* sectors are numbered from 1 after an erase */
  /* The end of the head sector: one past its last written quad-word. */
  uint32_t base = (uint32_t)head * S(r);
  uint32_t end = FLOG_QW;
  for (uint32_t off = S(r); off > FLOG_QW; off -= FLOG_QW) {
    if (!r->ops->read(r->user, base + off - FLOG_QW, q) || !is_erased(q)) {
      end = off;
      break;
    }
  }
  r->gap_pending = end > FLOG_QW; /* something after the header: leave a gap */
  r->wr = base + end;
  if (r->wr % S(r) == 0) r->wr %= SIZE(r); /* head full: the next one opens on the first write */
  /* Keep the sector after the head erased (an erase a power cut stopped). */
  uint32_t ahead = (r->wr % S(r) == 0) ? r->wr / S(r) : ((uint32_t)head + 1u) % r->n_sec;
  if (!(r->clean & BIT(ahead)) && r->seq[ahead] == 0) erase_start(r, ahead);
}

/* ------------------------------------------------------------------ */
/* Writing                                                             */
/* ------------------------------------------------------------------ */

void flog_ring_service(flog_ring_t* r, bool wait)
{
  while (!r->failed) {
    if (!erase_done(r, wait)) return; /* the bank is busy: keep queueing */
    if (r->fifo_n == 0) return;
    if (r->wr % S(r) == 0) { /* open the next sector */
      uint32_t k = r->wr / S(r);
      if (!(r->clean & BIT(k))) { /* normally erased ahead; not after a scan of junk */
        erase_start(r, k);
        continue;
      }
      uint8_t h[FLOG_QW];
      memset(h, 0, sizeof h);
      h[0] = FLOG_REC_SECTOR;
      h[1] = 'F';
      h[2] = 'L';
      h[3] = 'S';
      wr32(&h[4], r->next_seq);
      wr32(&h[8], ~r->next_seq);
      h[12] = (uint8_t)r->tag;
      h[13] = (uint8_t)(r->tag >> 8);
      r->clean &= ~BIT(k);
      if (!r->ops->program(r->user, r->wr, h)) r->prog_err = true;
      r->seq[k] = r->next_seq++;
      r->wr += FLOG_QW;
      uint32_t ahead = (k + 1u) % r->n_sec;
      if (!(r->clean & BIT(ahead))) erase_start(r, ahead); /* the oldest data goes now */
      continue;
    }
    if (r->gap_pending) {
      r->gap_pending = false;
      r->wr = (r->wr + FLOG_QW) % SIZE(r);
      continue;
    }
    if (!r->ops->program(r->user, r->wr, r->fifo[r->fifo_head])) r->prog_err = true;
    r->fifo_head = (r->fifo_head + 1u) % FLOG_RING_FIFO;
    r->fifo_n--;
    r->wr = (r->wr + FLOG_QW) % SIZE(r);
  }
  r->fifo_n = 0; /* failed: drop what is queued */
}

void flog_ring_push(flog_ring_t* r, const uint8_t q[FLOG_QW])
{
  if (r->failed) return;
  if (r->fifo_n == FLOG_RING_FIFO) flog_ring_service(r, true);
  if (r->failed) return;
  memcpy(r->fifo[(r->fifo_head + r->fifo_n) % FLOG_RING_FIFO], q, FLOG_QW);
  r->fifo_n++;
}

bool flog_ring_erase_all(flog_ring_t* r)
{
  (void)erase_done(r, true);
  bool ok = true;
  for (uint32_t k = 0; k < r->n_sec; k++) {
    r->erasing = (int32_t)k;
    r->ops->erase_start(r->user, k);
    if (r->ops->erase_poll(r->user, true) != FLOG_ERASE_OK) ok = false;
    r->erasing = -1;
  }
  r->erases += r->n_sec;
  bool keep_err = r->prog_err;
  flog_ring_scan(r);
  r->prog_err = keep_err;
  r->failed = !ok;
  return ok;
}

/* ------------------------------------------------------------------ */
/* Reading                                                             */
/* ------------------------------------------------------------------ */

uint32_t flog_ring_segments(const flog_ring_t* r, flog_seg_fn fn, void* user)
{
  uint32_t total = 0;
  uint32_t last = 0;
  for (;;) { /* sectors in seq order (at most 32: a selection pass each) */
    int32_t k = -1;
    for (uint32_t i = 0; i < r->n_sec; i++)
      if (r->seq[i] > last && (k < 0 || r->seq[i] < r->seq[k])) k = (int32_t)i;
    if (k < 0) break;
    last = r->seq[k];
    uint32_t base = (uint32_t)k * S(r);
    uint32_t end = base + S(r);
    if (r->wr > base && r->wr < end) end = r->wr; /* the head: written so far */
    uint32_t len = end - base - FLOG_QW;
    if (len) {
      if (fn) fn(user, base + FLOG_QW, len);
      total += len;
    }
  }
  return total;
}

uint32_t flog_ring_capacity(const flog_ring_t* r)
{
  return (r->n_sec - 1u) * (S(r) - FLOG_QW);
}
