/*
 * dev_flog.c — the flight log: everything the device sees on the APEX link,
 * kept in flash so it can fly with no PC attached and be read out after
 * landing (`flog dump`, or //reference_device/tools:apex_flight_log).
 *
 * NUCLEO-H533RE only. The log owns flash bank 2 (0x08040000, 256 KB, 32 x
 * 8 KB sectors); the firmware runs from bank 1, so writing the log never
 * stalls the code. Records come from flog_enc.c, are staged 16 bytes at a
 * time (the H5's quad-word write unit) and go to flog_ring.c, which keeps the
 * bank as a ring: when it is full the oldest sector is erased and written
 * over, a sector ahead of the writer. A session starts at the first complete
 * APEX frame received after boot, so a bench power-up on USB alone (or a
 * floating RX line) writes nothing; the device's own beacons before then are
 * not logged.
 *
 * Power can drop at any moment (landing): see flog_ring.h. A quad-word cut
 * mid-program can fail ECC: the read then raises NMI, which stm32h5xx_it.c
 * turns into a flag (g_flash_eccd) instead of a hang.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dev_state.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(STM32H533xx)

#include "flog_enc.h"
#include "flog_ring.h"
#include "main.h"

_Static_assert(APEX_MAX_ENCODED_FRAME_LENGTH <= FLOG_FRAME_MAX, "FLOG_FRAME_MAX too small");

#define FLOG_BASE     0x08040000u
#define FLOG_SIZE     0x40000u
#define FLOG_SECTORS  (FLOG_SIZE / FLASH_SECTOR_SIZE)
#define QW            FLOG_QW
#define FLUSH_MS      2000u /* a partial quad-word waits at most this long */
#define PIN_POLL_MS   10u
#define DUMP_LINE     64u
#define ERASE_TIMEOUT_MS 1000u

_Static_assert(FLOG_SECTORS <= FLOG_RING_MAX_SECTORS, "too many sectors for the ring");

extern volatile uint32_t g_flash_eccd; /* stm32h5xx_it.c: double-ECC NMIs taken */
extern uint32_t _sidata, _sdata, _edata;

static const char* s_unavail;  /* NULL = usable, else why not */
static bool s_on = true;       /* `flog off` pauses recording until reboot */
static bool s_session;         /* this boot's session has started */
static uint16_t s_sessions;    /* sessions in flash (+ this one) */
static uint16_t s_seq_next;

static flog_ring_t s_ring;
static uint32_t s_erase_t0, s_erase_ms_last, s_erase_ms_max;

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
/* Flash (bank 2) for flog_ring                                        */
/* ------------------------------------------------------------------ */

/* Read one quad-word; false if it failed ECC. */
static bool h5_read(void* user, uint32_t off, uint8_t out[QW])
{
  (void)user;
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

static bool h5_program(void* user, uint32_t off, const uint8_t q[QW])
{
  (void)user;
  uint32_t w[4]; /* HAL reads the source as words */
  memcpy(w, q, QW);
  HAL_FLASH_Unlock();
  HAL_StatusTypeDef r = HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, FLOG_BASE + off, (uint32_t)w);
  HAL_FLASH_Lock();
  return r == HAL_OK;
}

/* Sector erase started and left running (HAL_FLASHEx_Erase would wait it
 * out): the main loop goes on, and flog_ring holds writes until it is done. */
static void h5_erase_start(void* user, uint32_t sector)
{
  (void)user;
  HAL_FLASH_Unlock();
  uint32_t err = FLASH_NS->NSSR & FLASH_FLAG_SR_ERRORS;
  if (err) FLASH_NS->NSCCR = err;
  FLASH_NS->NSCR &= ~(FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_SNB | FLASH_CR_BKSEL);
  FLASH_NS->NSCR |= FLASH_CR_SER | FLASH_CR_BKSEL | (sector << FLASH_CR_SNB_Pos) | FLASH_CR_START;
  s_erase_t0 = HAL_GetTick();
}

static int h5_erase_poll(void* user, bool wait)
{
  (void)user;
  bool timed_out = false;
  while (FLASH_NS->NSSR & (FLASH_FLAG_BSY | FLASH_FLAG_WBNE | FLASH_FLAG_DBNE)) {
    if (!wait) return FLOG_ERASE_BUSY;
    if (HAL_GetTick() - s_erase_t0 > ERASE_TIMEOUT_MS) {
      timed_out = true;
      break;
    }
  }
  uint32_t ms = HAL_GetTick() - s_erase_t0;
  s_erase_ms_last = ms;
  if (ms > s_erase_ms_max) s_erase_ms_max = ms;
  uint32_t err = FLASH_NS->NSSR & FLASH_FLAG_SR_ERRORS;
  if (err) FLASH_NS->NSCCR = err;
  FLASH_NS->NSCR &= ~(FLASH_CR_SER | FLASH_CR_SNB | FLASH_CR_BKSEL);
  HAL_FLASH_Lock();
  HAL_ICACHE_Invalidate(); /* the sector's old lines */
  return (err || timed_out) ? FLOG_ERASE_FAILED : FLOG_ERASE_OK;
}

static const flog_flash_ops_t s_ops = {h5_read, h5_program, h5_erase_start, h5_erase_poll};

static void program_qbuf(void)
{
  if (s_qlen == 0) return;
  if (s_qlen < QW) memset(&s_qbuf[s_qlen], FLOG_REC_PAD, QW - s_qlen);
  s_qlen = 0;
  flog_ring_push(&s_ring, s_qbuf);
}

static void put_bytes(void* user, const uint8_t* p, size_t n)
{
  (void)user;
  while (n--) {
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

/* Count the sessions in what reads back (BOOT records start quad-words). */
static void count_boot(void* user, uint32_t off, uint32_t len)
{
  (void)user;
  uint8_t q[QW];
  for (uint32_t o = off; o < off + len; o += QW) {
    if (!h5_read(NULL, o, q)) continue;
    if (q[0] == FLOG_REC_BOOT && q[1] == 'F' && q[2] == 'L' && q[3] == 'G') {
      s_sessions++;
      uint16_t seq = (uint16_t)(q[6] | (q[7] << 8));
      if ((uint16_t)(seq + 1u) > s_seq_next) s_seq_next = (uint16_t)(seq + 1u);
    }
  }
}

static void scan(void)
{
  HAL_ICACHE_Invalidate();
  flog_ring_scan(&s_ring);
  s_sessions = 0;
  s_seq_next = 1;
  (void)flog_ring_segments(&s_ring, count_boot, NULL);
  /* Sector headers carry the session number too: it keeps counting after the
   * ring has written over the BOOT records. */
  if ((uint16_t)(s_ring.max_tag + 1u) > s_seq_next) s_seq_next = (uint16_t)(s_ring.max_tag + 1u);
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
  return s_unavail == NULL && s_on && !s_ring.failed;
}

/* Open this boot's session (at the first frame from the host). */
static bool ensure_session(uint32_t now_ms)
{
  if (!recording()) return false;
  if (s_session) return true;
  program_qbuf(); /* BOOT starts a quad-word (nothing is pending here, normally) */
  s_session = true;
  s_pins = read_pins();
  s_ring.tag = s_seq_next;
  flog_enc_boot(&s_enc, s_seq_next++, s_pins, now_ms);
  s_sessions++;
  return true;
}

/* Everything recorded so far into flash (before a dump, or on `flog off`). */
static void flush_all(void)
{
  if (s_session) flog_enc_checkpoint(&s_enc);
  program_qbuf();
  flog_ring_service(&s_ring, true);
}

/* ------------------------------------------------------------------ */
/* Hooks from the app                                                  */
/* ------------------------------------------------------------------ */

void dev_flog_quiesce(void)
{
  if (s_unavail == NULL) flog_ring_service(&s_ring, true);
}

void dev_flog_init(void)
{
  flog_enc_init(&s_enc, put_bytes, NULL);
  flog_ring_init(&s_ring, &s_ops, NULL, FLOG_SECTORS, FLASH_SECTOR_SIZE);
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
  if (s_unavail) return;
  flog_ring_service(&s_ring, false); /* queued writes, once an erase is over */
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
/* REPL: flog [status|on|off|erase|dump|fill <KB>]                    */
/* ------------------------------------------------------------------ */

static uint32_t used_bytes(void)
{
  return flog_ring_segments(&s_ring, NULL, NULL) + s_ring.fifo_n * QW + s_qlen;
}

static void print_status(void)
{
  if (s_unavail) {
    vcp("flog: unavailable (%s)\r\n", s_unavail);
    return;
  }
  const char* now = !s_on ? "off" : s_ring.failed ? "stopped (flash erase failed)"
                    : s_session ? "recording" : "waiting for APEX traffic";
  uint32_t used = used_bytes(), cap = flog_ring_capacity(&s_ring);
  vcp("flog: %s  used=%lu/%lu bytes (%lu%%)  sessions=%u\r\n", now, (unsigned long)used,
      (unsigned long)cap, (unsigned long)(used * 100u / cap), s_sessions);
  vcp("flog: when full the oldest is written over; %s\r\n",
      s_ring.wrapped ? "it has been (the oldest session may start part-way)" : "nothing has been yet");
  if (s_session)
    vcp("flog: this session: %lu frames, %lu written in full, the rest folded\r\n",
        (unsigned long)s_enc.n_frames, (unsigned long)s_enc.n_literal);
  if (s_ring.erases)
    vcp("flog: %lu sector erase(s) this boot (%lu held data), last %lu ms, longest %lu ms\r\n",
        (unsigned long)s_ring.erases, (unsigned long)s_ring.overwritten,
        (unsigned long)s_erase_ms_last, (unsigned long)s_erase_ms_max);
  if (s_ring.prog_err) vcp("flog: a flash write failed this boot (that quad-word is lost)\r\n");
  if (s_ring.bad_qw) vcp("flog: %lu quad-word(s) fail ECC (power cut mid-write)\r\n",
                         (unsigned long)s_ring.bad_qw);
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

static uint32_t s_dump_pos, s_dump_crc;

/* One run of flash, as `#FLOG d` lines numbered by stream offset. */
static void dump_seg(void* user, uint32_t off, uint32_t len)
{
  static const char hexd[] = "0123456789abcdef";
  (void)user;
  char line[24 + 2u * DUMP_LINE + 2];
  for (uint32_t o = 0; o < len; o += DUMP_LINE) {
    uint8_t chunk[DUMP_LINE];
    uint32_t take = (len - o < DUMP_LINE) ? len - o : DUMP_LINE;
    for (uint32_t q = 0; q < take; q += QW)
      if (!h5_read(NULL, off + o + q, &chunk[q]))
        vcp("#FLOG bad %08lx\r\n", (unsigned long)(s_dump_pos + q));
    s_dump_crc = crc32_update(s_dump_crc, chunk, take);
    int h = snprintf(line, sizeof line, "#FLOG d %08lx ", (unsigned long)s_dump_pos);
    for (uint32_t i = 0; i < take; i++) {
      line[h++] = hexd[chunk[i] >> 4];
      line[h++] = hexd[chunk[i] & 0x0Fu];
    }
    line[h++] = '\r';
    line[h++] = '\n';
    vcp_bytes(line, (uint16_t)h);
    s_dump_pos += take;
  }
}

/* `#FLOG begin`, then the stream oldest first, one `#FLOG d <offset> <hex>`
 * per 64 bytes or less (`#FLOG bad <offset>` ahead of a line for each
 * quad-word that fails ECC; its bytes are sent as zeros), then `#FLOG end`
 * with a CRC-32 over the bytes as sent. Offsets count stream bytes, not
 * flash addresses. wrapped=1: the oldest data was written over, so the
 * stream may start inside a session. */
static void dump(void)
{
  flush_all();
  HAL_ICACHE_Invalidate();
  uint32_t size = flog_ring_segments(&s_ring, NULL, NULL);
  vcp("#FLOG begin size=%lu cap=%lu ver=%u wrapped=%u\r\n", (unsigned long)size,
      (unsigned long)flog_ring_capacity(&s_ring), (unsigned)FLOG_FORMAT_VERSION,
      s_ring.wrapped ? 1u : 0u);
  s_dump_pos = 0;
  s_dump_crc = 0;
  (void)flog_ring_segments(&s_ring, dump_seg, NULL);
  vcp("#FLOG end size=%lu crc=%08lx\r\n", (unsigned long)s_dump_pos, (unsigned long)s_dump_crc);
}

static void erase(void)
{
  vcp("erasing bank 2 (%u sectors)...\r\n", (unsigned)FLOG_SECTORS);
  s_qlen = 0;
  bool ok = flog_ring_erase_all(&s_ring);
  scan();
  s_ring.prog_err = false;
  if (!ok) vcp("?? erase failed\r\n");
  else vcp("ok: flight log empty (longest sector erase %lu ms)\r\n", (unsigned long)s_erase_ms_max);
}

/* Test aid: push `kb` KB of PAD quad-words through the real write path, to
 * go round the ring (erase-ahead, overwriting) in seconds instead of hours.
 * PAD is no record, so the session around it still decodes. */
static void fill(uint32_t kb)
{
  uint32_t t0 = HAL_GetTick();
  uint8_t zero[QW] = {0};
  program_qbuf();
  for (uint32_t i = 0; i < kb * 1024u / QW; i++) {
    flog_ring_push(&s_ring, zero);
    flog_ring_service(&s_ring, false);
  }
  flog_ring_service(&s_ring, true);
  vcp("ok: %lu KB of PAD written in %lu ms\r\n", (unsigned long)kb,
      (unsigned long)(HAL_GetTick() - t0));
  print_status();
}

void dev_flog_cmd(int argc, char* argv[])
{
  const char* sub = (argc >= 2) ? argv[1] : "status";
  if (argc == 3 && strcmp(sub, "fill") == 0) {
    if (!s_unavail && recording()) fill((uint32_t)strtoul(argv[2], NULL, 10));
    else print_status();
    return;
  }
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
  else vcp("?? usage: flog [status|on|off|dump|erase|fill <KB>]\r\n");
}

void dev_flog_status_line(void)
{
  if (s_unavail) return;
  vcp("flog: %s, %lu/%lu bytes used%s, %u session(s)\r\n",
      !s_on ? "off" : s_ring.failed ? "STOPPED" : s_session ? "recording" : "waiting",
      (unsigned long)used_bytes(), (unsigned long)flog_ring_capacity(&s_ring),
      s_ring.wrapped ? " (wrapped)" : "", s_sessions);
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
void dev_flog_quiesce(void) {}

#endif
