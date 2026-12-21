/*
 * flog_ring_host.c — runs the firmware's flight-log ring (App/Src/flog_ring.c)
 * on the PC against a simulated flash, for test_flight_log.py: wrap-around,
 * erases that take a while, power cuts mid-erase and mid-write, ECC failures.
 *
 *   flog_ring_host <sectors> <sector_size> [erase_polls]
 *
 * erase_polls: how many non-waiting polls an erase stays busy (default 3).
 * Commands on stdin, one per line:
 *
 *   qw <32 hex>     queue one quad-word of stream
 *   tick            one main-loop pass (flog_ring_service, no waiting)
 *   sync            flog_ring_service(wait): everything into flash
 *   boot            power cycle: RAM state (and anything queued) is lost,
 *                   then flog_ring_scan
 *   cut             power cut mid-operation, then boot: a running erase leaves
 *                   its sector half-erased junk; otherwise the next quad-word
 *                   slot is left failing ECC (cut mid-program). Prints
 *                   "cut erase <sector>" or "cut program <offset>".
 *   bad <hex off>   that quad-word fails ECC from now on
 *   junk <sector>   fill a sector with old-format data (no header)
 *   tag <n>         the tag the next sector header gets
 *   eraseall        flog_ring_erase_all
 *   dump            print the stream as it reads back:
 *                     stream <hex>     (one line; ECC-failed quad-words as zeros)
 *                     bad <stream off> (each)
 *                     stats wrapped=… erases=… overwritten=… bad_qw=… cap=… queued=… max_tag=…
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "flog_ring.h"

static uint8_t* s_flash;
static uint8_t* s_bad; /* per quad-word */
static uint32_t s_sec_size, s_n_sec;
static int s_erase_sector = -1;
static int s_erase_left;
static int s_erase_polls = 3;

static bool sim_read(void* u, uint32_t off, uint8_t out[FLOG_QW])
{
  (void)u;
  if (s_bad[off / FLOG_QW]) return false;
  memcpy(out, s_flash + off, FLOG_QW);
  return true;
}

static bool sim_program(void* u, uint32_t off, const uint8_t q[FLOG_QW])
{
  (void)u;
  if (s_erase_sector >= 0) {
    fprintf(stderr, "program at %#x while sector %d erases\n", (unsigned)off, s_erase_sector);
    exit(3);
  }
  for (unsigned i = 0; i < FLOG_QW; i++)
    if (s_flash[off + i] != 0xFF) {
      fprintf(stderr, "program at %#x over written flash\n", (unsigned)off);
      exit(3);
    }
  memcpy(s_flash + off, q, FLOG_QW);
  return true;
}

static void sim_erase_start(void* u, uint32_t k)
{
  (void)u;
  if (s_erase_sector >= 0) {
    fprintf(stderr, "erase of %u while %d erases\n", (unsigned)k, s_erase_sector);
    exit(3);
  }
  s_erase_sector = (int)k;
  s_erase_left = s_erase_polls;
}

static void finish_erase(void)
{
  uint32_t base = (uint32_t)s_erase_sector * s_sec_size;
  memset(s_flash + base, 0xFF, s_sec_size);
  memset(s_bad + base / FLOG_QW, 0, s_sec_size / FLOG_QW);
  s_erase_sector = -1;
}

static int sim_erase_poll(void* u, bool wait)
{
  (void)u;
  if (s_erase_sector < 0) return FLOG_ERASE_OK;
  if (!wait && s_erase_left-- > 0) return FLOG_ERASE_BUSY;
  finish_erase();
  return FLOG_ERASE_OK;
}

static const flog_flash_ops_t s_ops = {sim_read, sim_program, sim_erase_start, sim_erase_poll};
static flog_ring_t s_ring;

static int hexval(int c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

typedef struct {
  uint32_t n;
} dump_ctx_t;

static void dump_seg(void* user, uint32_t off, uint32_t len)
{
  dump_ctx_t* d = user;
  for (uint32_t q = 0; q < len; q += FLOG_QW) {
    bool bad = s_bad[(off + q) / FLOG_QW];
    for (unsigned i = 0; i < FLOG_QW; i++) printf("%02x", bad ? 0 : s_flash[off + q + i]);
  }
  d->n += len;
}

static void dump_bad(void* user, uint32_t off, uint32_t len)
{
  dump_ctx_t* d = user;
  for (uint32_t q = 0; q < len; q += FLOG_QW)
    if (s_bad[(off + q) / FLOG_QW]) printf("bad %x\n", (unsigned)(d->n + q));
  d->n += len;
}

static void boot(void)
{
  if (s_erase_sector >= 0) finish_erase(); /* a power cycle does not stop the flash mid-erase here */
  flog_ring_init(&s_ring, &s_ops, NULL, s_n_sec, s_sec_size);
  flog_ring_scan(&s_ring);
}

int main(int argc, char** argv)
{
  if (argc < 3) {
    fprintf(stderr, "usage: flog_ring_host <sectors> <sector_size> [erase_polls]\n");
    return 2;
  }
  s_n_sec = (uint32_t)strtoul(argv[1], NULL, 0);
  s_sec_size = (uint32_t)strtoul(argv[2], NULL, 0);
  if (argc > 3) s_erase_polls = atoi(argv[3]);
  s_flash = malloc(s_n_sec * s_sec_size);
  s_bad = calloc(s_n_sec * s_sec_size / FLOG_QW, 1);
  memset(s_flash, 0xFF, s_n_sec * s_sec_size);
  boot();

  static char line[256];
  while (fgets(line, sizeof line, stdin)) {
    char cmd[16], arg[64] = "";
    if (sscanf(line, "%15s %63s", cmd, arg) < 1) continue;
    if (strcmp(cmd, "qw") == 0) {
      uint8_t q[FLOG_QW];
      for (unsigned i = 0; i < FLOG_QW; i++) q[i] = (uint8_t)(hexval(arg[2 * i]) << 4 | hexval(arg[2 * i + 1]));
      flog_ring_push(&s_ring, q);
    } else if (strcmp(cmd, "tick") == 0) {
      flog_ring_service(&s_ring, false);
    } else if (strcmp(cmd, "sync") == 0) {
      flog_ring_service(&s_ring, true);
    } else if (strcmp(cmd, "boot") == 0) {
      boot();
    } else if (strcmp(cmd, "cut") == 0) {
      if (s_erase_sector >= 0) {
        uint32_t base = (uint32_t)s_erase_sector * s_sec_size;
        for (uint32_t i = 0; i < s_sec_size / 2; i++) s_flash[base + i] = (uint8_t)(0x5A ^ i);
        s_bad[base / FLOG_QW + 3] = 1;
        printf("cut erase %d\n", s_erase_sector);
        s_erase_sector = -1;
      } else {
        s_bad[s_ring.wr / FLOG_QW] = 1;
        memset(s_flash + s_ring.wr, 0x33, FLOG_QW);
        printf("cut program %x\n", (unsigned)s_ring.wr);
      }
      boot();
    } else if (strcmp(cmd, "bad") == 0) {
      s_bad[strtoul(arg, NULL, 16) / FLOG_QW] = 1;
    } else if (strcmp(cmd, "junk") == 0) {
      uint32_t k = (uint32_t)strtoul(arg, NULL, 0);
      for (uint32_t i = 0; i < s_sec_size; i++) s_flash[k * s_sec_size + i] = (uint8_t)(i % 7 == 0 ? 0x02 : i);
    } else if (strcmp(cmd, "tag") == 0) {
      s_ring.tag = (uint16_t)strtoul(arg, NULL, 0);
    } else if (strcmp(cmd, "eraseall") == 0) {
      flog_ring_erase_all(&s_ring);
    } else if (strcmp(cmd, "dump") == 0) {
      dump_ctx_t d = {0};
      printf("stream ");
      flog_ring_segments(&s_ring, dump_seg, &d);
      printf("\n");
      d.n = 0;
      flog_ring_segments(&s_ring, dump_bad, &d);
      printf("stats wrapped=%d erases=%u overwritten=%u bad_qw=%u cap=%u queued=%u failed=%d max_tag=%u\n",
             s_ring.wrapped, (unsigned)s_ring.erases, (unsigned)s_ring.overwritten,
             (unsigned)s_ring.bad_qw, (unsigned)flog_ring_capacity(&s_ring), (unsigned)s_ring.fifo_n,
             s_ring.failed, (unsigned)s_ring.max_tag);
    } else {
      fprintf(stderr, "bad line: %s", line);
      return 2;
    }
    fflush(stdout);
  }
  return 0;
}
