/*
 * prof_store.h — saved device profiles in flash, so a board powers up with
 * the profile you chose instead of the built-in default, and the profiles you
 * fly can be swapped from the REPL with no PC-side files.
 *
 * Pure C, no HAL: the firmware (dev_prof.c) hands it the board's flash
 * operations, the PC test (tools/prof_store_test.c) a simulated flash with
 * power cuts and ECC failures, so the store that flies is the store that is
 * tested.
 *
 * Layout. The store is PROF_SLOTS numbered slots plus a boot slot, kept as one
 * PROF_IMG_BYTES image. Two copies of the image live in two separately
 * erasable flash areas (A = copy 0, B = copy 1). Every change writes the
 * whole image to the copy that does not hold the current one, with the
 * sequence number one higher, and the copy with the highest sequence number
 * whose check value holds is the one used. A power cut mid-save therefore
 * leaves the previous copy, untouched, in charge.
 *
 *   header (16 bytes): 'A' 'P' 'R' 'F' fmt:u8 nslots:u8 boot:u8 0 seq:u32 crc:u32
 *   slot (PROF_SLOT_BYTES each):
 *     used:u8 n:u8 act:u8 0 exec:u16 enable:u16 disable:u16 0 x6
 *     name[16] (NUL-padded)
 *     n x 16-byte precondition, then zeros to DEV_MAX_PRECOND:
 *       label[4] src start_auto pin active_high ms:u32 cond auto_trigger param:u16
 *
 * Little-endian; crc is CRC-32 (IEEE) over the header's first 12 bytes and
 * every slot. The header is written last, after the slots it covers.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef PROF_STORE_H
#define PROF_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dev_profile.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PROF_QW         16u /* flash write unit the ops take (H5 quad-word; G0 writes it as 2) */
#define PROF_SLOTS      8u  /* slots are numbered 1..PROF_SLOTS */
#define PROF_NAME_MAX   15u
#define PROF_FMT        1u
#define PROF_HDR_BYTES  16u
#define PROF_SLOT_BYTES (32u + DEV_MAX_PRECOND * 16u)
#define PROF_IMG_BYTES  (PROF_HDR_BYTES + PROF_SLOTS * PROF_SLOT_BYTES)
#define PROF_BOOT_NONE  0u

typedef struct {
  /* off: bytes from the start of that copy's area, a multiple of PROF_QW.
   * read: false if the quad-word fails ECC (out is then undefined).
   * program: false on error. erase: blocking, whole copy area. */
  bool (*read)(void* user, uint8_t copy, uint32_t off, uint8_t out[PROF_QW]);
  bool (*program)(void* user, uint8_t copy, uint32_t off, const uint8_t q[PROF_QW]);
  bool (*erase)(void* user, uint8_t copy);
} prof_flash_ops_t;

enum { PROF_COPY_EMPTY = 0, PROF_COPY_VALID = 1, PROF_COPY_BAD = 2 };

typedef struct {
  const prof_flash_ops_t* ops;
  void* user;
  uint8_t img[PROF_IMG_BYTES];  /* the image in use (all slots empty if none) */
  uint8_t work[PROF_IMG_BYTES]; /* the next image, while it is being written */
  int8_t cur;                   /* copy holding img, -1 = none (store empty) */
  uint32_t seq;
  uint8_t copy_state[2];        /* PROF_COPY_*, as found at init / after writes */
} prof_store_t;

/* Read both copies and take the newest one that checks out. Erases nothing. */
void prof_store_init(prof_store_t* s, const prof_flash_ops_t* ops, void* user);

/* Slot n (1..PROF_SLOTS): false if it is empty, out of range or does not
 * decode. name may be NULL; otherwise PROF_NAME_MAX + 1 bytes. */
bool prof_store_get(const prof_store_t* s, uint8_t n, dev_profile_t* out, char* name);
bool prof_store_used(const prof_store_t* s, uint8_t n);
uint8_t prof_store_boot(const prof_store_t* s); /* 1..PROF_SLOTS or PROF_BOOT_NONE */
uint8_t prof_store_count(const prof_store_t* s);

/* Changes. Each writes a new image (see Layout) and returns NULL, or a static
 * message saying why nothing changed. */
const char* prof_store_put(prof_store_t* s, uint8_t n, const dev_profile_t* p, const char* name);
const char* prof_store_del(prof_store_t* s, uint8_t n);
const char* prof_store_set_boot(prof_store_t* s, uint8_t n); /* PROF_BOOT_NONE clears it */
/* Erase both copies: every slot empty, no boot slot. */
const char* prof_store_wipe(prof_store_t* s);

/* For tests and tools. */
uint32_t prof_store_crc32(uint32_t crc, const uint8_t* p, size_t n);
bool prof_store_name_ok(const char* name);

#ifdef __cplusplus
}
#endif

#endif /* PROF_STORE_H */
