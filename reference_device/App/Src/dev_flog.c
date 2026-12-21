/*
 * dev_flog.c — the flight log: everything the device sees on the APEX link,
 * kept in flash so it can fly with no PC attached and be read out after
 * landing (`flog dump`, or //reference_device/tools:apex_flight_log).
 *
 * NUCLEO-H533RE only. The log owns flash bank 2 (0x08040000, 256 KB, 32 x
 * 8 KB sectors); the firmware runs from bank 1, so programming never stalls
 * the code. Records come from flog_enc.c and are staged 16 bytes at a time
 * (the H5's quad-word write unit). A session starts at the first complete
 * APEX frame received after boot, so a bench power-up on USB alone (or a
 * floating RX line) writes nothing; the device's own beacons before then are
 * not logged.
 *
 * Power can drop at any moment (landing). At boot the end of the log is found
 * by scanning back from the top for the last written quad-word, and one
 * erased quad-word is left before the new session, so a cut write never makes
 * the reader run one session into the next. A quad-word cut mid-program can
 * fail ECC: the read then raises NMI, which stm32h5xx_it.c turns into a flag
 * (g_flash_eccd) instead of a hang.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dev_state.h"

#include <stdio.h>
#include <string.h>

#if defined(STM32H533xx)

#include "flog_enc.h"
#include "main.h"

_Static_assert(APEX_MAX_ENCODED_FRAME_LENGTH <= FLOG_FRAME_MAX, "FLOG_FRAME_MAX too small");

#define FLOG_BASE     0x08040000u
#define FLOG_SIZE     0x40000u
#define FLOG_SECTORS  (FLOG_SIZE / FLASH_SECTOR_SIZE)
#define QW            16u
#define FLUSH_MS      2000u /* a partial quad-word waits at most this long */
#define PIN_POLL_MS   10u
#define DUMP_LINE     64u

extern volatile uint32_t g_flash_eccd; /* stm32h5xx_it.c: double-ECC NMIs taken */
extern uint32_t _sidata, _sdata, _edata;

static const char* s_unavail;  /* NULL = usable, else why not */
static bool s_on = true;       /* `flog off` pauses recording until reboot */
static bool s_session;         /* this boot's session has started */
static bool s_full;
static bool s_prog_err;
static uint32_t s_wr;          /* offset of the next quad-word to program */
static uint16_t s_sessions;    /* sessions already in flash at boot (+ this one) */
static uint16_t s_seq_next;
static uint32_t s_bad_qw;      /* ECC-failed quad-words seen by the last scan */

static uint8_t s_qbuf[QW] __attribute__((aligned(4)));
static uint8_t s_qlen;
static uint32_t s_qbuf_since;

static flog_enc_t s_enc;

static uint8_t s_rx_buf[APEX_MAX_ENCODED_FRAME_LENGTH];
static uint16_t s_rx_len;
static bool s_rx_ovf;
static bool s_rx_synced = true;

static uint8_t s_pins;
static uint32_t s_pin_ms;

/* ------------------------------------------------------------------ */
/* Flash                                                               */
/* ------------------------------------------------------------------ */

/* Read one quad-word; false if it failed ECC (its bytes are then zeros). */
static bool read_qw(uint32_t off, uint8_t out[QW])
{
  uint32_t before = g_flash_eccd;
  const volatile uint32_t* src = (const volatile uint32_t*)(FLOG_BASE + off);
  uint32_t w[4];
  for (unsigned i = 0; i < 4u; i++) w[i] = src[i];
  __DSB();
  if (g_flash_eccd != before) {
    memset(out, 0, QW);
    return false;
  }
  memcpy(out, w, QW);
  return true;
}

static bool erased(const uint8_t q[QW])
{
  for (unsigned i = 0; i < QW; i++)
    if (q[i] != 0xFFu) return false;
  return true;
}

static void program_qbuf(void)
{
  if (s_qlen == 0) return;
  if (s_qlen < QW) memset(&s_qbuf[s_qlen], FLOG_REC_PAD, QW - s_qlen);
  s_qlen = 0;
  if (s_wr + QW > FLOG_SIZE) {
    s_full = true;
    return;
  }
  HAL_FLASH_Unlock();
  HAL_StatusTypeDef r = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, FLOG_BASE + s_wr,
                                          (uint32_t)s_qbuf);
  HAL_FLASH_Lock();
  if (r != HAL_OK) s_prog_err = true; /* the quad-word is spent either way */
  s_wr += QW;
  if (s_wr >= FLOG_SIZE) s_full = true;
}

static void put_bytes(void* user, const uint8_t* p, size_t n)
{
  (void)user;
  while (n--) {
    if (s_full) return;
    if (s_qlen == 0) s_qbuf_since = HAL_GetTick();
    s_qbuf[s_qlen++] = *p++;
    if (s_qlen == QW) program_qbuf();
  }
}

/* No FLASH_SIZE check: that macro reads the factory flash-size word at
 * 0x08FFF80C, and on the H5 that read hard-faults while ICACHE is enabled
 * (it hung this init on the first board). The build targets the 512 KB
 * STM32H533RE, so bank 2 is where FLOG_BASE says. */
static const char* check_layout(void)
{
  if (READ_BIT(FLASH->OPTSR_CUR, FLASH_OPTSR_SWAP_BANK) != 0u) return "flash banks are swapped";
  uint32_t image_end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
  if (image_end > FLOG_BASE) return "firmware image reaches into bank 2";
  return NULL;
}

/* Find the end of the log and count its sessions. */
static void scan(void)
{
  uint8_t q[QW];
  HAL_ICACHE_Invalidate();
  s_bad_qw = 0;
  uint32_t end = 0; /* one past the last written quad-word */
  for (uint32_t off = FLOG_SIZE; off > 0; off -= QW) {
    if (!read_qw(off - QW, q) || !erased(q)) {
      end = off;
      break;
    }
  }
  s_sessions = 0;
  s_seq_next = 1;
  for (uint32_t off = 0; off < end; off += QW) {
    if (!read_qw(off, q)) {
      s_bad_qw++;
      continue;
    }
    if (q[0] == FLOG_REC_BOOT && q[1] == 'F' && q[2] == 'L' && q[3] == 'G') {
      s_sessions++;
      uint16_t seq = (uint16_t)(q[6] | (q[7] << 8));
      if ((uint16_t)(seq + 1u) > s_seq_next) s_seq_next = (uint16_t)(seq + 1u);
    }
  }
  /* Leave one erased quad-word after a previous session (see the header). */
  s_wr = end ? end + QW : 0;
  s_full = (s_wr >= FLOG_SIZE);
  s_qlen = 0;
  s_session = false;
}

static uint8_t read_pins(void)
{
  return (uint8_t)((dev_app_pin_level(APEX_ACTIVATION_GPIO_PIN3) ? 1u : 0u) |
                   (dev_app_pin_level(APEX_ACTIVATION_GPIO_PIN4) ? 2u : 0u));
}

static bool recording(void)
{
  return s_unavail == NULL && s_on && !s_full;
}

/* Open this boot's session (at the first frame from the host). */
static bool ensure_session(uint32_t now_ms)
{
  if (!recording()) return false;
  if (s_session) return true;
  program_qbuf(); /* BOOT starts a quad-word (nothing is pending here, normally) */
  s_session = true;
  s_pins = read_pins();
  flog_enc_boot(&s_enc, s_seq_next++, s_pins, now_ms);
  s_sessions++;
  return true;
}

/* Everything recorded so far into flash (before a dump, or on `flog off`). */
static void flush_all(void)
{
  if (s_session) flog_enc_checkpoint(&s_enc);
  program_qbuf();
}

/* ------------------------------------------------------------------ */
/* Hooks from the app                                                  */
/* ------------------------------------------------------------------ */

void dev_flog_init(void)
{
  flog_enc_init(&s_enc, put_bytes, NULL);
  s_unavail = check_layout();
  if (s_unavail == NULL) scan();
}

void dev_flog_rx_bytes(const uint8_t* p, size_t n, uint32_t now_ms)
{
  if (n == 0) return;
  if (!recording()) {
    s_rx_len = 0; /* track the frame boundary only, as the monitor does */
    s_rx_ovf = false;
    s_rx_synced = (p[n - 1u] == 0u);
    return;
  }
  for (size_t i = 0; i < n; i++) {
    uint8_t c = p[i];
    if (!s_rx_synced) {
      if (c == 0u) s_rx_synced = true;
      continue;
    }
    if (c != 0u) {
      if (s_rx_len < sizeof s_rx_buf) s_rx_buf[s_rx_len++] = c;
      else s_rx_ovf = true;
      continue;
    }
    /* Line noise on an unplugged RX never makes a whole frame: the session
     * opens at the first one, not at the first byte. */
    if (s_rx_ovf) {
      if (s_session) flog_enc_event(&s_enc, FLOG_EV_RX_OVERSIZE, now_ms);
    } else if (s_rx_len && ensure_session(now_ms)) {
      flog_enc_frame(&s_enc, FLOG_DIR_RX, s_rx_buf, s_rx_len, now_ms);
    }
    s_rx_len = 0;
    s_rx_ovf = false;
  }
}

void dev_flog_rx_reset(uint32_t now_ms)
{
  s_rx_len = 0;
  s_rx_ovf = false;
  s_rx_synced = false;
  if (s_session && recording()) flog_enc_event(&s_enc, FLOG_EV_RX_ERROR, now_ms);
}

/* The library's frame includes the trailing 0x00; strip it like #TX does. */
void dev_flog_tx_frame(const uint8_t* bytes, size_t n, uint32_t now_ms)
{
  if (!s_session || !recording()) return; /* beacons before the host is heard: not logged */
  size_t body = (n && bytes[n - 1u] == 0u) ? n - 1u : n;
  if (body) flog_enc_frame(&s_enc, FLOG_DIR_TX, bytes, body, now_ms);
}

void dev_flog_tick(uint32_t now_ms)
{
  if (!s_session || !recording()) return;
  if ((uint32_t)(now_ms - s_pin_ms) >= PIN_POLL_MS) {
    s_pin_ms = now_ms;
    uint8_t pins = read_pins();
    if (pins != s_pins) {
      s_pins = pins;
      flog_enc_pins(&s_enc, pins, now_ms);
    }
  }
  flog_enc_tick(&s_enc, now_ms);
  if (s_qlen && (uint32_t)(now_ms - s_qbuf_since) >= FLUSH_MS) program_qbuf();
}

/* ------------------------------------------------------------------ */
/* REPL: flog [status|on|off|erase|dump]                               */
/* ------------------------------------------------------------------ */

static void print_status(void)
{
  if (s_unavail) {
    vcp("flog: unavailable (%s)\r\n", s_unavail);
    return;
  }
  const char* now = !s_on ? "off" : s_full ? "full" : s_session ? "recording" : "waiting for APEX traffic";
  uint32_t used = s_wr + s_qlen;
  vcp("flog: %s  used=%lu/%lu bytes (%lu%%)  sessions=%u\r\n", now, (unsigned long)used,
      (unsigned long)FLOG_SIZE, (unsigned long)(used * 100u / FLOG_SIZE), s_sessions);
  if (s_session)
    vcp("flog: this session: %lu frames, %lu written in full, the rest folded\r\n",
        (unsigned long)s_enc.n_frames, (unsigned long)s_enc.n_literal);
  if (s_prog_err) vcp("flog: a flash write failed this boot (that quad-word is lost)\r\n");
  if (s_bad_qw) vcp("flog: %lu quad-word(s) fail ECC (power cut mid-write)\r\n",
                    (unsigned long)s_bad_qw);
}

static uint32_t crc32_update(uint32_t crc, const uint8_t* p, size_t n)
{
  crc = ~crc;
  while (n--) {
    crc ^= *p++;
    for (unsigned k = 0; k < 8u; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

/* `#FLOG begin`, one `#FLOG d <offset> <hex>` per 64 bytes (`#FLOG bad <offset>`
 * ahead of a line for each quad-word that fails ECC; its bytes are sent as
 * zeros), then `#FLOG end` with a CRC-32 over the bytes as sent. */
static void dump(void)
{
  static const char hexd[] = "0123456789abcdef";
  flush_all();
  HAL_ICACHE_Invalidate();
  vcp("#FLOG begin size=%lu cap=%lu ver=%u\r\n", (unsigned long)s_wr, (unsigned long)FLOG_SIZE,
      (unsigned)FLOG_FORMAT_VERSION);
  uint32_t crc = 0;
  char line[24 + 2u * DUMP_LINE + 2];
  for (uint32_t off = 0; off < s_wr; off += DUMP_LINE) {
    uint8_t chunk[DUMP_LINE];
    uint32_t take = (s_wr - off < DUMP_LINE) ? s_wr - off : DUMP_LINE;
    for (uint32_t q = 0; q < take; q += QW)
      if (!read_qw(off + q, &chunk[q])) vcp("#FLOG bad %08lx\r\n", (unsigned long)(off + q));
    crc = crc32_update(crc, chunk, take);
    int h = snprintf(line, sizeof line, "#FLOG d %08lx ", (unsigned long)off);
    for (uint32_t i = 0; i < take; i++) {
      line[h++] = hexd[chunk[i] >> 4];
      line[h++] = hexd[chunk[i] & 0x0Fu];
    }
    line[h++] = '\r';
    line[h++] = '\n';
    vcp_bytes(line, (uint16_t)h);
  }
  vcp("#FLOG end size=%lu crc=%08lx\r\n", (unsigned long)s_wr, (unsigned long)crc);
}

static void erase(void)
{
  vcp("erasing bank 2 (%u sectors)...\r\n", (unsigned)FLOG_SECTORS);
  FLASH_EraseInitTypeDef ei = {0};
  ei.TypeErase = FLASH_TYPEERASE_SECTORS;
  ei.Banks = FLASH_BANK_2;
  ei.Sector = 0;
  ei.NbSectors = FLOG_SECTORS;
  uint32_t bad = 0;
  HAL_FLASH_Unlock();
  HAL_StatusTypeDef r = HAL_FLASHEx_Erase(&ei, &bad);
  HAL_FLASH_Lock();
  scan();
  s_prog_err = false;
  if (r != HAL_OK) vcp("?? erase failed at sector %lu\r\n", (unsigned long)bad);
  else vcp("ok: flight log empty\r\n");
}

void dev_flog_cmd(int argc, char* argv[])
{
  const char* sub = (argc >= 2) ? argv[1] : "status";
  if (argc > 2) sub = "?";
  if (strcmp(sub, "status") == 0) print_status();
  else if (s_unavail) print_status();
  else if (strcmp(sub, "on") == 0) {
    s_on = true;
    print_status();
  } else if (strcmp(sub, "off") == 0) {
    flush_all();
    s_on = false;
    print_status();
  } else if (strcmp(sub, "dump") == 0) dump();
  else if (strcmp(sub, "erase") == 0) erase();
  else vcp("?? usage: flog [status|on|off|dump|erase]\r\n");
}

void dev_flog_status_line(void)
{
  if (s_unavail) return;
  vcp("flog: %s, %lu/%lu bytes used, %u session(s)\r\n",
      !s_on ? "off" : s_full ? "FULL" : s_session ? "recording" : "waiting",
      (unsigned long)(s_wr + s_qlen), (unsigned long)FLOG_SIZE, s_sessions);
}

#else /* NUCLEO-G071RB: no room for a log (128 KB flash) */

void dev_flog_init(void) {}
void dev_flog_rx_bytes(const uint8_t* p, size_t n, uint32_t now_ms)
{
  (void)p;
  (void)n;
  (void)now_ms;
}
void dev_flog_rx_reset(uint32_t now_ms) { (void)now_ms; }
void dev_flog_tx_frame(const uint8_t* bytes, size_t n, uint32_t now_ms)
{
  (void)bytes;
  (void)n;
  (void)now_ms;
}
void dev_flog_tick(uint32_t now_ms) { (void)now_ms; }
void dev_flog_cmd(int argc, char* argv[])
{
  (void)argc;
  (void)argv;
  vcp("?? the flight log needs a NUCLEO-H533RE\r\n");
}
void dev_flog_status_line(void) {}

#endif
