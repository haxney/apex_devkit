/*
 * prof_store.c — saved device profiles in flash, two copies written in turn.
 * See prof_store.h for the layout and the power-cut argument.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "prof_store.h"

#include <string.h>

_Static_assert(PROF_HDR_BYTES % PROF_QW == 0u, "header must be whole quad-words");
_Static_assert(PROF_SLOT_BYTES % PROF_QW == 0u, "slots must be whole quad-words");
_Static_assert(PROF_SLOTS < 255u, "slot numbers are u8");

static const uint8_t MAGIC[4] = {'A', 'P', 'R', 'F'};

/* ------------------------------------------------------------------ */
/* Bytes                                                               */
/* ------------------------------------------------------------------ */

static void put16(uint8_t* p, uint16_t v)
{
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t* p, uint32_t v)
{
  for (unsigned i = 0; i < 4u; i++) p[i] = (uint8_t)(v >> (8u * i));
}

static uint16_t get16(const uint8_t* p)
{
  return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get32(const uint8_t* p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint32_t prof_store_crc32(uint32_t crc, const uint8_t* p, size_t n)
{
  crc = ~crc;
  while (n--)
  {
    crc ^= *p++;
    for (unsigned k = 0; k < 8u; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

static uint32_t image_crc(const uint8_t* img)
{
  uint32_t c = prof_store_crc32(0, img, 12u);
  return prof_store_crc32(c, img + PROF_HDR_BYTES, PROF_IMG_BYTES - PROF_HDR_BYTES);
}

static uint8_t* slot_ptr(uint8_t* img, uint8_t n)
{
  return img + PROF_HDR_BYTES + (uint32_t)(n - 1u) * PROF_SLOT_BYTES;
}

static const uint8_t* slot_cptr(const uint8_t* img, uint8_t n)
{
  return img + PROF_HDR_BYTES + (uint32_t)(n - 1u) * PROF_SLOT_BYTES;
}

static bool alnum(char c)
{
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}

bool prof_store_name_ok(const char* name)
{
  size_t len = strlen(name);
  if (len == 0u || len > PROF_NAME_MAX) return false;
  for (size_t i = 0; i < len; i++)
    if (!alnum(name[i]) && name[i] != '_' && name[i] != '-' && name[i] != '.') return false;
  return true;
}

/* ------------------------------------------------------------------ */
/* Slot codec                                                          */
/* ------------------------------------------------------------------ */

static void encode_slot(uint8_t* d, const dev_profile_t* p, const char* name)
{
  memset(d, 0, PROF_SLOT_BYTES);
  d[0] = 1u;
  d[1] = p->n;
  d[2] = p->activations;
  put16(d + 4, p->exec_ms);
  put16(d + 6, p->enable_ms);
  put16(d + 8, p->disable_ms);
  if (name) strncpy((char*)d + 16, name, PROF_NAME_MAX);
  for (uint8_t i = 0; i < p->n && i < DEV_MAX_PRECOND; i++)
  {
    const dev_precond_cfg_t* pc = &p->pre[i];
    uint8_t* q = d + 32u + 16u * i;
    for (unsigned k = 0; k < DEV_LABEL_MAX && pc->label[k]; k++) q[k] = (uint8_t)pc->label[k];
    q[4] = pc->src;
    q[5] = pc->start_auto ? 1u : 0u;
    q[6] = pc->pin;
    q[7] = pc->active_high ? 1u : 0u;
    put32(q + 8, pc->ms);
    q[12] = pc->cond;
    q[13] = pc->auto_trigger ? 1u : 0u;
    put16(q + 14, pc->param);
  }
}

/* false if the slot is empty or holds something no firmware would write. */
static bool decode_slot(const uint8_t* d, dev_profile_t* p, char* name)
{
  if (d[0] != 1u || d[1] > DEV_MAX_PRECOND || d[2] == 0u) return false;
  memset(p, 0, sizeof(*p));
  p->n = d[1];
  p->activations = d[2];
  p->exec_ms = get16(d + 4);
  p->enable_ms = get16(d + 6);
  p->disable_ms = get16(d + 8);
  for (uint8_t i = 0; i < p->n; i++)
  {
    const uint8_t* q = d + 32u + 16u * i;
    dev_precond_cfg_t* pc = &p->pre[i];
    memcpy(pc->label, q, DEV_LABEL_MAX);
    pc->label[DEV_LABEL_MAX] = '\0';
    if (pc->label[0] == '\0') return false;
    for (size_t k = 0; k < strlen(pc->label); k++)
      if (!alnum(pc->label[k])) return false;
    if (q[4] > DEV_SRC_MANUAL || q[5] > 1u || q[7] > 1u || q[13] > 1u) return false;
    pc->src = q[4];
    pc->start_auto = q[5] != 0u;
    pc->pin = q[6];
    pc->active_high = q[7] != 0u;
    pc->ms = get32(q + 8);
    pc->cond = q[12];
    pc->auto_trigger = q[13] != 0u;
    pc->param = get16(q + 14);
  }
  if (name)
  {
    memcpy(name, d + 16, PROF_NAME_MAX);
    name[PROF_NAME_MAX] = '\0';
  }
  return true;
}

/* ------------------------------------------------------------------ */
/* Copies                                                              */
/* ------------------------------------------------------------------ */

/* Read one copy into buf; its PROF_COPY_* state. */
static uint8_t read_copy(prof_store_t* s, uint8_t copy, uint8_t* buf)
{
  bool erased = true;
  for (uint32_t off = 0; off < PROF_IMG_BYTES; off += PROF_QW)
  {
    if (!s->ops->read(s->user, copy, off, buf + off)) return PROF_COPY_BAD;
    for (unsigned i = 0; i < PROF_QW && erased; i++)
      if (buf[off + i] != 0xFFu) erased = false;
  }
  if (erased) return PROF_COPY_EMPTY;
  if (memcmp(buf, MAGIC, 4) != 0 || buf[4] != PROF_FMT || buf[5] != PROF_SLOTS ||
      buf[6] > PROF_SLOTS)
    return PROF_COPY_BAD;
  if (get32(buf + 12) != image_crc(buf)) return PROF_COPY_BAD;
  return PROF_COPY_VALID;
}

static void empty_image(uint8_t* img)
{
  memset(img, 0, PROF_IMG_BYTES);
}

void prof_store_init(prof_store_t* s, const prof_flash_ops_t* ops, void* user)
{
  memset(s, 0, sizeof(*s));
  s->ops = ops;
  s->user = user;
  s->cur = -1;
  empty_image(s->img);

  uint32_t seq[2] = {0, 0};
  for (uint8_t c = 0; c < 2u; c++)
  {
    s->copy_state[c] = read_copy(s, c, s->work);
    if (s->copy_state[c] != PROF_COPY_VALID) continue;
    seq[c] = get32(s->work + 8);
    /* Newer wins; sequence numbers compare modulo 2^32. */
    if (s->cur < 0 || (int32_t)(seq[c] - s->seq) > 0)
    {
      s->cur = (int8_t)c;
      s->seq = seq[c];
      memcpy(s->img, s->work, PROF_IMG_BYTES);
    }
  }
}

/* Write s->work (slots and boot already filled in) to the copy not in use. */
static const char* commit(prof_store_t* s)
{
  uint8_t target = (s->cur == 0) ? 1u : 0u;
  uint32_t seq = s->seq + 1u;
  memcpy(s->work, MAGIC, 4);
  s->work[4] = PROF_FMT;
  s->work[5] = PROF_SLOTS;
  s->work[7] = 0u;
  put32(s->work + 8, seq);
  put32(s->work + 12, image_crc(s->work));

  s->copy_state[target] = PROF_COPY_BAD; /* until it reads back */
  if (!s->ops->erase(s->user, target)) return "flash erase failed";
  /* Slots first, header (which makes the copy count) last. */
  for (uint32_t off = PROF_HDR_BYTES; off < PROF_IMG_BYTES; off += PROF_QW)
    if (!s->ops->program(s->user, target, off, s->work + off)) return "flash write failed";
  if (!s->ops->program(s->user, target, 0, s->work)) return "flash write failed";

  uint8_t q[PROF_QW];
  for (uint32_t off = 0; off < PROF_IMG_BYTES; off += PROF_QW)
    if (!s->ops->read(s->user, target, off, q) || memcmp(q, s->work + off, PROF_QW) != 0)
      return "flash read-back did not match";

  s->copy_state[target] = PROF_COPY_VALID;
  s->cur = (int8_t)target;
  s->seq = seq;
  memcpy(s->img, s->work, PROF_IMG_BYTES);
  return NULL;
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

bool prof_store_get(const prof_store_t* s, uint8_t n, dev_profile_t* out, char* name)
{
  if (n < 1u || n > PROF_SLOTS) return false;
  dev_profile_t tmp;
  if (!decode_slot(slot_cptr(s->img, n), &tmp, name)) return false;
  if (out) *out = tmp;
  return true;
}

bool prof_store_used(const prof_store_t* s, uint8_t n)
{
  return n >= 1u && n <= PROF_SLOTS && slot_cptr(s->img, n)[0] == 1u;
}

uint8_t prof_store_boot(const prof_store_t* s)
{
  return s->cur < 0 ? PROF_BOOT_NONE : s->img[6];
}

uint8_t prof_store_count(const prof_store_t* s)
{
  uint8_t k = 0;
  for (uint8_t n = 1; n <= PROF_SLOTS; n++)
    if (prof_store_used(s, n)) k++;
  return k;
}

const char* prof_store_put(prof_store_t* s, uint8_t n, const dev_profile_t* p, const char* name)
{
  if (n < 1u || n > PROF_SLOTS) return "no such slot";
  if (p->n > DEV_MAX_PRECOND) return "too many preconditions";
  if (name && name[0] && !prof_store_name_ok(name)) return "bad name";
  memcpy(s->work, s->img, PROF_IMG_BYTES);
  encode_slot(slot_ptr(s->work, n), p, name);
  return commit(s);
}

const char* prof_store_del(prof_store_t* s, uint8_t n)
{
  if (n < 1u || n > PROF_SLOTS) return "no such slot";
  if (!prof_store_used(s, n)) return "slot is already empty";
  memcpy(s->work, s->img, PROF_IMG_BYTES);
  memset(slot_ptr(s->work, n), 0, PROF_SLOT_BYTES);
  if (s->work[6] == n) s->work[6] = PROF_BOOT_NONE; /* don't boot an empty slot */
  return commit(s);
}

const char* prof_store_set_boot(prof_store_t* s, uint8_t n)
{
  if (n > PROF_SLOTS) return "no such slot";
  if (n != PROF_BOOT_NONE && !prof_store_get(s, n, NULL, NULL)) return "slot is empty";
  memcpy(s->work, s->img, PROF_IMG_BYTES);
  s->work[6] = n;
  return commit(s);
}

const char* prof_store_wipe(prof_store_t* s)
{
  bool ok = true;
  for (uint8_t c = 0; c < 2u; c++)
  {
    if (s->ops->erase(s->user, c)) s->copy_state[c] = PROF_COPY_EMPTY;
    else
    {
      s->copy_state[c] = PROF_COPY_BAD;
      ok = false;
    }
  }
  s->cur = -1;
  s->seq = 0;
  empty_image(s->img);
  return ok ? NULL : "flash erase failed";
}
