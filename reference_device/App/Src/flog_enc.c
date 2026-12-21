/*
 * flog_enc.c — flight-log record encoder; format in flog_enc.h.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "flog_enc.h"

#include <string.h>

static size_t put_varint(uint8_t* out, uint32_t v)
{
  size_t n = 0;
  while (v >= 0x80u) {
    out[n++] = (uint8_t)(v | 0x80u);
    v >>= 7;
  }
  out[n++] = (uint8_t)v;
  return n;
}

/* Stamp relative to the previous timestamped record; moves the reference. */
static uint32_t take_dt(flog_enc_t* e, uint32_t now_ms)
{
  uint32_t dt = (uint32_t)(now_ms - e->last_t);
  e->last_t = now_ms;
  return dt;
}

static const flog_hframe_t* back(const flog_enc_t* e, uint8_t k) /* k = 1: newest */
{
  return &e->hist[(uint8_t)(e->hist_head + FLOG_HIST - (k - 1u)) % FLOG_HIST];
}

static bool same(const flog_hframe_t* h, uint8_t dir, const uint8_t* p, size_t n)
{
  return h->dir == dir && h->len == n && memcmp(h->data, p, n) == 0;
}

static void push(flog_enc_t* e, uint8_t dir, const uint8_t* p, size_t n)
{
  e->hist_head = (uint8_t)((e->hist_head + 1u) % FLOG_HIST);
  flog_hframe_t* h = &e->hist[e->hist_head];
  h->dir = dir;
  h->len = (uint16_t)n;
  memcpy(h->data, p, n);
  if (e->hist_n < FLOG_HIST) e->hist_n++;
}

void flog_enc_init(flog_enc_t* e, flog_put_fn put, void* user)
{
  memset(e, 0, sizeof *e);
  e->put = put;
  e->user = user;
}

void flog_enc_checkpoint(flog_enc_t* e)
{
  if (!e->run_p || !e->run_pending) return;
  uint8_t hdr[1u + 1u + 5u];
  size_t n = 0;
  hdr[n++] = FLOG_REC_REPEAT;
  hdr[n++] = e->run_p;
  n += put_varint(&hdr[n], e->run_pending);
  e->put(e->user, hdr, n);
  e->put(e->user, e->run_dt, e->run_dlen);
  e->run_pending = 0;
  e->run_dlen = 0;
}

static void close_run(flog_enc_t* e)
{
  flog_enc_checkpoint(e);
  e->run_p = 0;
}

void flog_enc_boot(flog_enc_t* e, uint16_t seq, uint8_t pins, uint32_t now_ms)
{
  flog_put_fn put = e->put;
  void* user = e->user;
  flog_enc_init(e, put, user);
  e->last_t = now_ms;
  const uint8_t rec[FLOG_BOOT_LEN] = {
      FLOG_REC_BOOT, 'F', 'L', 'G', (uint8_t)FLOG_FORMAT_VERSION, pins,
      (uint8_t)seq, (uint8_t)(seq >> 8),
      (uint8_t)now_ms, (uint8_t)(now_ms >> 8), (uint8_t)(now_ms >> 16), (uint8_t)(now_ms >> 24),
  };
  e->put(e->user, rec, sizeof rec);
}

/* One more copy in the open run: buffer its stamp. */
static void add_copy(flog_enc_t* e, uint8_t dir, const uint8_t* p, size_t n, uint32_t now_ms)
{
  if (e->run_dlen + 5u > FLOG_RUN_DT_MAX) flog_enc_checkpoint(e);
  if (e->run_pending == 0) e->last_emit_t = now_ms; /* checkpoint clock starts */
  e->run_dlen = (uint8_t)(e->run_dlen + put_varint(&e->run_dt[e->run_dlen], take_dt(e, now_ms)));
  e->run_pending++;
  push(e, dir, p, n);
}

void flog_enc_frame(flog_enc_t* e, uint8_t dir, const uint8_t* p, size_t n, uint32_t now_ms)
{
  if (n > FLOG_FRAME_MAX) n = FLOG_FRAME_MAX;
  e->n_frames++;

  if (e->run_p) {
    if (same(back(e, e->run_p), dir, p, n)) {
      add_copy(e, dir, p, n, now_ms);
      return;
    }
    close_run(e);
  }

  /* Shortest cycle that this frame continues. One match is enough to open a
   * run: a copy costs only its stamp, never more than the frame itself. */
  for (uint8_t k = 1; k <= e->hist_n; k++) {
    if (same(back(e, k), dir, p, n)) {
      e->run_p = k;
      add_copy(e, dir, p, n, now_ms);
      return;
    }
  }

  uint8_t hdr[1u + 5u + 5u];
  size_t h = 0;
  hdr[h++] = (dir == FLOG_DIR_TX) ? FLOG_REC_TX : FLOG_REC_RX;
  h += put_varint(&hdr[h], take_dt(e, now_ms));
  h += put_varint(&hdr[h], (uint32_t)n);
  e->put(e->user, hdr, h);
  if (n) e->put(e->user, p, n);
  e->n_literal++;
  push(e, dir, p, n);
}

static void put_small(flog_enc_t* e, uint8_t type, uint8_t val, uint32_t now_ms)
{
  close_run(e); /* keeps the stream in order; the next frame re-opens the run */
  uint8_t rec[1u + 5u + 1u];
  size_t n = 0;
  rec[n++] = type;
  n += put_varint(&rec[n], take_dt(e, now_ms));
  rec[n++] = val;
  e->put(e->user, rec, n);
}

void flog_enc_pins(flog_enc_t* e, uint8_t pins, uint32_t now_ms)
{
  put_small(e, FLOG_REC_PINS, pins, now_ms);
}

void flog_enc_event(flog_enc_t* e, uint8_t code, uint32_t now_ms)
{
  put_small(e, FLOG_REC_EVENT, code, now_ms);
}

void flog_enc_tick(flog_enc_t* e, uint32_t now_ms)
{
  if (e->run_p && e->run_pending &&
      (uint32_t)(now_ms - e->last_emit_t) >= FLOG_CHECKPOINT_MS)
    flog_enc_checkpoint(e);
}
