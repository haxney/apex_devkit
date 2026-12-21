/*
 * flog_enc.h — flight-log record encoder: the byte stream the reference device
 * keeps in flash while it flies with no PC attached (see dev_flog.c for the
 * storage side, reference_device/README.md "Flight log" for the format).
 *
 * Pure C, no HAL: the firmware hands it a `put` callback that appends to
 * flash; the host-side test harness (tools/flog_enc_host.c) hands it one that
 * writes stdout, so the encoder that flies is the encoder that is tested.
 *
 * Records (multi-byte integers little-endian; `v` = unsigned LEB128 varint;
 * `dt` = ms since the previous timestamped record of the session):
 *
 *   00                          PAD     filler up to a 16-byte flash write
 *   01 'F' 'L' 'G' ver pins seq:u16 uptime_ms:u32
 *                               BOOT    starts a session, 16-byte aligned
 *   02 dt:v len:v bytes[len]    RX      host -> device frame (COBS-encoded,
 *   03 dt:v len:v bytes[len]    TX      device -> host        0x00 excluded)
 *   04 period:u8 count:v dt:v[count]
 *                               REPEAT  the next `count` frames are each a
 *                                       copy of the frame `period` places
 *                                       before it (period 1..FLOG_HIST), each
 *                                       with its own dt
 *   05 dt:v pins:u8             PINS    connector Pin 3 (bit 0) / Pin 4 (bit 1)
 *   06 dt:v code:u8             EVENT   FLOG_EV_*
 *   FF                          (erased) no record: skip to the next 16 bytes
 *
 * REPEAT is how heartbeats fold: host STATUS, device HEARTBEAT, device STATUS
 * cycling unchanged is one "period 3" run, and each copy costs only its time
 * stamp (one or two bytes). A run open for FLOG_CHECKPOINT_MS, or whose stamps
 * fill FLOG_RUN_DT_MAX, is written out and continued by the next REPEAT, so a
 * power cut loses at most that much.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef FLOG_ENC_H
#define FLOG_ENC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FLOG_FORMAT_VERSION 1u

#define FLOG_REC_PAD    0x00u
#define FLOG_REC_BOOT   0x01u
#define FLOG_REC_RX     0x02u
#define FLOG_REC_TX     0x03u
#define FLOG_REC_REPEAT 0x04u
#define FLOG_REC_PINS   0x05u
#define FLOG_REC_EVENT  0x06u
#define FLOG_REC_ERASED 0xFFu

#define FLOG_BOOT_LEN 12u

#define FLOG_EV_RX_ERROR    1u /* UART overrun/framing/noise: RX bytes lost */
#define FLOG_EV_RX_OVERSIZE 2u /* RX frame longer than the encoded maximum, dropped */

#define FLOG_DIR_RX 0u
#define FLOG_DIR_TX 1u

#define FLOG_HIST          8u    /* longest repeating cycle folded, in frames */
#define FLOG_FRAME_MAX     288u  /* >= APEX_MAX_ENCODED_FRAME_LENGTH */
#define FLOG_CHECKPOINT_MS 5000u /* longest an open REPEAT run stays in RAM */
#define FLOG_RUN_DT_MAX    96u   /* bytes of copy stamps buffered per REPEAT */

typedef void (*flog_put_fn)(void* user, const uint8_t* p, size_t n);

typedef struct {
  uint16_t len;
  uint8_t dir;
  uint8_t data[FLOG_FRAME_MAX];
} flog_hframe_t;

typedef struct {
  flog_put_fn put;
  void* user;

  uint32_t last_t;      /* stamp of the previous timestamped record */
  uint32_t last_emit_t; /* when the open run was last written out */

  flog_hframe_t hist[FLOG_HIST]; /* the last frames of the stream, copies included */
  uint8_t hist_head;             /* index of the newest */
  uint8_t hist_n;

  uint8_t run_p;        /* period of the open REPEAT run, 0 = none */
  uint32_t run_pending; /* copies matched but not yet written */
  uint8_t run_dt[FLOG_RUN_DT_MAX]; /* their stamps, as varints */
  uint8_t run_dlen;

  uint32_t n_frames;    /* frames seen this session */
  uint32_t n_literal;   /* of which written out in full */
} flog_enc_t;

void flog_enc_init(flog_enc_t* e, flog_put_fn put, void* user);
/* Start a session: forgets the history and writes BOOT (the caller aligns it). */
void flog_enc_boot(flog_enc_t* e, uint16_t seq, uint8_t pins, uint32_t now_ms);
void flog_enc_frame(flog_enc_t* e, uint8_t dir, const uint8_t* p, size_t n, uint32_t now_ms);
void flog_enc_pins(flog_enc_t* e, uint8_t pins, uint32_t now_ms);
void flog_enc_event(flog_enc_t* e, uint8_t code, uint32_t now_ms);
/* Write out the open run's pending copies (the run itself stays open). */
void flog_enc_checkpoint(flog_enc_t* e);
/* Checkpoint if the open run has waited FLOG_CHECKPOINT_MS. */
void flog_enc_tick(flog_enc_t* e, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* FLOG_ENC_H */
