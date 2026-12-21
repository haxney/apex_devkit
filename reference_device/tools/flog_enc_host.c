/*
 * flog_enc_host.c — runs the firmware's flight-log encoder (App/Src/flog_enc.c)
 * on the PC, for test_flight_log.py. Reads events on stdin, writes the encoded
 * byte stream on stdout, laid out as dev_flog.c lays it out in flash: BOOT on a
 * 16-byte boundary, one erased quad-word between boots, and a partial
 * quad-word padded with 0x00 once its first byte is FLUSH_MS old.
 *
 *   boot <seq> <pins> <ms>
 *   rx|tx <ms> <hex>
 *   pins <ms> <bits>
 *   event <ms> <code>
 *   tick <ms>           a main-loop pass with nothing new (run checkpoints)
 *   flush               pad the open quad-word now
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "flog_enc.h"

#define FLUSH_MS 2000u /* as dev_flog.c */

static unsigned long s_out;  /* bytes written */
static uint32_t s_now;       /* time of the command being run */
static uint32_t s_qw_since;  /* when the open quad-word got its first byte */

static void put(void* user, const uint8_t* p, size_t n)
{
  (void)user;
  if (n && s_out % 16u == 0) s_qw_since = s_now;
  fwrite(p, 1, n, stdout);
  s_out += n;
}

static void pad_to_qw(uint8_t fill)
{
  while (s_out % 16u) {
    fputc(fill, stdout);
    s_out++;
  }
}

static int hexval(int c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

int main(void)
{
  static flog_enc_t enc;
  static char line[2048];
  static uint8_t frame[FLOG_FRAME_MAX];
  flog_enc_init(&enc, put, NULL);
  int booted = 0;
  while (fgets(line, sizeof line, stdin)) {
    char cmd[16];
    unsigned long a = 0, b = 0, c = 0;
    char hex[1024];
    if (sscanf(line, "%15s", cmd) != 1) continue;
    if (strcmp(cmd, "flush") != 0 && sscanf(line, "%*s %lu", &a) == 1) {
      uint32_t t = (uint32_t)a;
      if (strcmp(cmd, "boot") == 0 && sscanf(line, "%*s %*s %*s %lu", &c) == 1) t = (uint32_t)c;
      if (booted && s_out % 16u && (uint32_t)(t - s_qw_since) >= FLUSH_MS) pad_to_qw(FLOG_REC_PAD);
      s_now = t;
    }
    if (strcmp(cmd, "boot") == 0 && sscanf(line, "%*s %lu %lu %lu", &a, &b, &c) == 3) {
      if (booted) {
        flog_enc_checkpoint(&enc);
        pad_to_qw(FLOG_REC_PAD);
        for (int i = 0; i < 16; i++) put(NULL, (const uint8_t*)"\xff", 1); /* the gap */
      }
      booted = 1;
      flog_enc_boot(&enc, (uint16_t)a, (uint8_t)b, (uint32_t)c);
    } else if ((strcmp(cmd, "rx") == 0 || strcmp(cmd, "tx") == 0) &&
               sscanf(line, "%*s %lu %1023s", &a, hex) == 2) {
      size_t n = 0;
      for (size_t i = 0; hex[i] && hex[i + 1] && n < sizeof frame; i += 2)
        frame[n++] = (uint8_t)(hexval(hex[i]) << 4 | hexval(hex[i + 1]));
      flog_enc_frame(&enc, cmd[0] == 't' ? FLOG_DIR_TX : FLOG_DIR_RX, frame, n, (uint32_t)a);
    } else if (strcmp(cmd, "pins") == 0 && sscanf(line, "%*s %lu %lu", &a, &b) == 2) {
      flog_enc_pins(&enc, (uint8_t)b, (uint32_t)a);
    } else if (strcmp(cmd, "event") == 0 && sscanf(line, "%*s %lu %lu", &a, &b) == 2) {
      flog_enc_event(&enc, (uint8_t)b, (uint32_t)a);
    } else if (strcmp(cmd, "tick") == 0 && sscanf(line, "%*s %lu", &a) == 1) {
      flog_enc_tick(&enc, (uint32_t)a);
    } else if (strcmp(cmd, "flush") == 0) {
      pad_to_qw(FLOG_REC_PAD);
    } else {
      fprintf(stderr, "bad line: %s", line);
      return 2;
    }
  }
  flog_enc_checkpoint(&enc);
  pad_to_qw(FLOG_REC_PAD);
  return 0;
}
