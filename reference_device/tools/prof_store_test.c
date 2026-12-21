/*
 * prof_store_test.c — the firmware's profile store (App/Src/prof_store.c) on a
 * simulated flash: round trips, the two copies taking turns, power cuts at
 * every point of a save, ECC failures and junk.
 *
 *   bazel test //reference_device/tools:prof_store_test
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "prof_store.h"

#define COPY_SIZE 4096u
#define NQW       (COPY_SIZE / PROF_QW)

static uint8_t s_flash[2][COPY_SIZE];
static uint8_t s_bad[2][NQW]; /* quad-word fails ECC */
static long s_ops;            /* program/erase operations so far */
static long s_cut_at = -1;    /* power fails during operation number s_cut_at */
static int s_cut;             /* set once it has */
static int s_failures;

#define CHECK(c)                                                         \
  do {                                                                   \
    if (!(c)) {                                                          \
      fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
      s_failures++;                                                      \
    }                                                                    \
  } while (0)

/* An operation the power cut interrupts. */
static bool cut_now(void)
{
  if (s_cut) return true; /* dead: nothing more happens */
  if (s_ops++ == s_cut_at) {
    s_cut = 1;
    return true;
  }
  return false;
}

static bool sim_read(void* u, uint8_t copy, uint32_t off, uint8_t out[PROF_QW])
{
  (void)u;
  if (s_bad[copy][off / PROF_QW]) return false;
  memcpy(out, s_flash[copy] + off, PROF_QW);
  return true;
}

static bool sim_program(void* u, uint8_t copy, uint32_t off, const uint8_t q[PROF_QW])
{
  (void)u;
  if (cut_now()) {
    /* Cut mid-program: half the bits landed and the ECC no longer matches. */
    if (!s_bad[copy][off / PROF_QW]) {
      for (unsigned i = 0; i < PROF_QW / 2u; i++) s_flash[copy][off + i] &= q[i];
      s_bad[copy][off / PROF_QW] = 1;
    }
    return false;
  }
  for (unsigned i = 0; i < PROF_QW; i++)
    if (s_flash[copy][off + i] != 0xFF) {
      fprintf(stderr, "program over unerased flash, copy %u off %#x\n", copy, (unsigned)off);
      exit(3);
    }
  memcpy(s_flash[copy] + off, q, PROF_QW);
  return true;
}

static bool sim_erase(void* u, uint8_t copy)
{
  (void)u;
  if (cut_now()) {
    /* Cut mid-erase: the first half is erased, the rest is left as it was. */
    memset(s_flash[copy], 0xFF, COPY_SIZE / 2u);
    memset(s_bad[copy], 0, NQW / 2u);
    return false;
  }
  memset(s_flash[copy], 0xFF, COPY_SIZE);
  memset(s_bad[copy], 0, NQW);
  return true;
}

static const prof_flash_ops_t OPS = {sim_read, sim_program, sim_erase};

static void blank_flash(void)
{
  memset(s_flash, 0xFF, sizeof s_flash);
  memset(s_bad, 0, sizeof s_bad);
  s_ops = 0;
  s_cut_at = -1;
  s_cut = 0;
}

/* Profile k: distinct values in every field, built over zeros so whole
 * structs compare. */
static dev_profile_t make(unsigned k)
{
  dev_profile_t p;
  memset(&p, 0, sizeof p);
  p.n = (uint8_t)(k % (DEV_MAX_PRECOND + 1u));
  p.activations = (uint8_t)(k == 0 ? 0xFF : k);
  p.exec_ms = (uint16_t)(100u + k);
  p.enable_ms = (uint16_t)(200u + k);
  p.disable_ms = (uint16_t)(300u + k);
  for (unsigned i = 0; i < p.n; i++) {
    dev_precond_cfg_t* pc = &p.pre[i];
    snprintf(pc->label, sizeof pc->label, "P%u", (i + k) % 100u);
    pc->src = (uint8_t)((i + k) % 3u);
    pc->start_auto = (i & 1u) != 0;
    pc->pin = (uint8_t)(3u + (i & 1u));
    pc->active_high = (i & 2u) != 0;
    pc->ms = 600000u - i * 7u - k;
    pc->cond = (uint8_t)(i + 1u);
    pc->param = (uint16_t)(65535u - i - k);
    pc->auto_trigger = (i & 4u) != 0;
  }
  return p;
}

static bool same(const dev_profile_t* a, const dev_profile_t* b)
{
  return memcmp(a, b, sizeof *a) == 0;
}

static void test_empty_flash(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  CHECK(s.cur == -1);
  CHECK(prof_store_count(&s) == 0);
  CHECK(prof_store_boot(&s) == PROF_BOOT_NONE);
  CHECK(!prof_store_get(&s, 1, NULL, NULL));
  CHECK(s.copy_state[0] == PROF_COPY_EMPTY && s.copy_state[1] == PROF_COPY_EMPTY);
}

static void test_round_trip_and_power_cycle(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  for (uint8_t n = 1; n <= PROF_SLOTS; n++) {
    dev_profile_t p = make(n * 3u);
    char name[16];
    snprintf(name, sizeof name, "profile_%u", n);
    CHECK(prof_store_put(&s, n, &p, name) == NULL);
  }
  CHECK(prof_store_set_boot(&s, 5) == NULL);

  prof_store_t r; /* power cycle */
  prof_store_init(&r, &OPS, NULL);
  CHECK(prof_store_count(&r) == PROF_SLOTS);
  CHECK(prof_store_boot(&r) == 5);
  for (uint8_t n = 1; n <= PROF_SLOTS; n++) {
    dev_profile_t want = make(n * 3u), got;
    char name[PROF_NAME_MAX + 1u], want_name[16];
    snprintf(want_name, sizeof want_name, "profile_%u", n);
    CHECK(prof_store_get(&r, n, &got, name));
    CHECK(same(&want, &got));
    CHECK(strcmp(name, want_name) == 0);
  }
}

static void test_full_profile_and_unlimited(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  dev_profile_t p = make(DEV_MAX_PRECOND); /* n = 16 */
  p.activations = 0xFF;
  CHECK(p.n == DEV_MAX_PRECOND);
  CHECK(prof_store_put(&s, 8, &p, NULL) == NULL);
  dev_profile_t got;
  char name[PROF_NAME_MAX + 1u];
  CHECK(prof_store_get(&s, 8, &got, name));
  CHECK(same(&p, &got));
  CHECK(name[0] == '\0');
}

static void test_copies_take_turns(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  dev_profile_t p = make(1);
  int8_t last = -1;
  for (int i = 0; i < 6; i++) {
    CHECK(prof_store_put(&s, 1, &p, "x") == NULL);
    CHECK(s.cur != last);
    CHECK(s.seq == (uint32_t)i + 1u);
    last = s.cur;
  }
  /* The older copy is still a valid image too. */
  CHECK(s.copy_state[0] == PROF_COPY_VALID && s.copy_state[1] == PROF_COPY_VALID);
}

static void test_delete_and_boot(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  dev_profile_t p = make(2);
  CHECK(prof_store_set_boot(&s, 2) != NULL); /* empty slot */
  CHECK(prof_store_put(&s, 2, &p, "two") == NULL);
  CHECK(prof_store_set_boot(&s, 2) == NULL);
  CHECK(prof_store_boot(&s) == 2);
  CHECK(prof_store_del(&s, 2) == NULL);
  CHECK(prof_store_boot(&s) == PROF_BOOT_NONE); /* never boot an empty slot */
  CHECK(prof_store_del(&s, 2) != NULL);
  CHECK(prof_store_put(&s, 3, &p, "three") == NULL);
  CHECK(prof_store_set_boot(&s, 3) == NULL);
  CHECK(prof_store_set_boot(&s, PROF_BOOT_NONE) == NULL);
  CHECK(prof_store_boot(&s) == PROF_BOOT_NONE);
  CHECK(prof_store_used(&s, 3));
}

static void test_bad_arguments_change_nothing(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  dev_profile_t p = make(4);
  long ops = s_ops;
  CHECK(prof_store_put(&s, 0, &p, "a") != NULL);
  CHECK(prof_store_put(&s, PROF_SLOTS + 1u, &p, "a") != NULL);
  CHECK(prof_store_put(&s, 1, &p, "has space") != NULL);
  CHECK(prof_store_put(&s, 1, &p, "sixteen_chars_xx") != NULL);
  CHECK(prof_store_set_boot(&s, PROF_SLOTS + 1u) != NULL);
  CHECK(s_ops == ops); /* no flash touched */
  CHECK(prof_store_name_ok("a.b-c_9"));
  CHECK(!prof_store_name_ok(""));
}

static void test_wipe(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  dev_profile_t p = make(5);
  CHECK(prof_store_put(&s, 1, &p, "a") == NULL);
  CHECK(prof_store_put(&s, 2, &p, "b") == NULL);
  CHECK(prof_store_wipe(&s) == NULL);
  CHECK(prof_store_count(&s) == 0);
  prof_store_t r;
  prof_store_init(&r, &OPS, NULL);
  CHECK(r.cur == -1 && prof_store_count(&r) == 0);
  CHECK(prof_store_put(&r, 1, &p, "again") == NULL);
}

/* Cut the power at every program/erase of one save: afterwards the store is
 * either all of the old image or all of the new one, never anything else. */
static void test_power_cut_at_every_point(void)
{
  dev_profile_t old = make(6), neu = make(7);

  /* How many operations one save takes. */
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  CHECK(prof_store_put(&s, 1, &old, "old") == NULL);
  CHECK(prof_store_set_boot(&s, 1) == NULL);
  long before = s_ops;
  CHECK(prof_store_put(&s, 1, &neu, "new") == NULL);
  long per_save = s_ops - before;
  CHECK(per_save == 1 + (long)(PROF_IMG_BYTES / PROF_QW));

  int saw_old = 0, saw_new = 0;
  for (long k = 0; k <= per_save; k++) {
    for (int round = 0; round < 2; round++) { /* target copy B, then copy A */
      blank_flash();
      prof_store_init(&s, &OPS, NULL);
      CHECK(prof_store_put(&s, 1, &old, "old") == NULL);
      CHECK(prof_store_set_boot(&s, 1) == NULL);
      if (round) CHECK(prof_store_put(&s, 2, &old, "pad") == NULL); /* flip the target */
      s_cut_at = s_ops + k;
      const char* err = prof_store_put(&s, 1, &neu, "new");
      CHECK((err == NULL) == (k == per_save));

      s_cut = 0;
      s_cut_at = -1;
      prof_store_t r; /* power back */
      prof_store_init(&r, &OPS, NULL);
      dev_profile_t got;
      char name[PROF_NAME_MAX + 1u];
      CHECK(prof_store_boot(&r) == 1);
      CHECK(prof_store_get(&r, 1, &got, name));
      if (strcmp(name, "old") == 0) {
        CHECK(same(&got, &old));
        CHECK(k < per_save);
        saw_old++;
      } else {
        CHECK(strcmp(name, "new") == 0 && same(&got, &neu));
        CHECK(k == per_save);
        saw_new++;
      }
      /* And the store still works: the next save goes through. */
      CHECK(prof_store_put(&r, 3, &neu, "after") == NULL);
      prof_store_t r2;
      prof_store_init(&r2, &OPS, NULL);
      CHECK(prof_store_used(&r2, 3) && prof_store_used(&r2, 1));
    }
  }
  CHECK(saw_old == 2 * (int)per_save && saw_new == 2);
}

static void test_ecc_failure_falls_back_to_older_copy(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  dev_profile_t a = make(8), b = make(9);
  CHECK(prof_store_put(&s, 1, &a, "a") == NULL);
  CHECK(prof_store_put(&s, 1, &b, "b") == NULL);
  s_bad[s.cur][3] = 1; /* newest copy: one quad-word fails ECC */
  prof_store_t r;
  prof_store_init(&r, &OPS, NULL);
  char name[PROF_NAME_MAX + 1u];
  dev_profile_t got;
  CHECK(prof_store_get(&r, 1, &got, name));
  CHECK(strcmp(name, "a") == 0 && same(&got, &a));
  CHECK(r.copy_state[0] == PROF_COPY_BAD || r.copy_state[1] == PROF_COPY_BAD);
  /* The next save goes to the damaged copy and makes it current again. */
  CHECK(prof_store_put(&r, 1, &b, "b2") == NULL);
  prof_store_t r2;
  prof_store_init(&r2, &OPS, NULL);
  CHECK(prof_store_get(&r2, 1, &got, name) && strcmp(name, "b2") == 0);
}

static void test_junk_and_flipped_bits_are_rejected(void)
{
  blank_flash();
  for (unsigned i = 0; i < COPY_SIZE; i++) s_flash[0][i] = (uint8_t)(i * 37u + 11u);
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  CHECK(s.cur == -1 && s.copy_state[0] == PROF_COPY_BAD);
  CHECK(s.copy_state[1] == PROF_COPY_EMPTY);

  dev_profile_t p = make(10);
  CHECK(prof_store_put(&s, 4, &p, "four") == NULL); /* goes to copy A (junk) or B */
  int8_t c = s.cur;
  s_flash[c][PROF_HDR_BYTES + 3u * PROF_SLOT_BYTES + 40u] ^= 0x01; /* one bit in slot 4 */
  prof_store_t r;
  prof_store_init(&r, &OPS, NULL);
  CHECK(r.copy_state[c] == PROF_COPY_BAD);
  CHECK(!prof_store_used(&r, 4)); /* the other copy never had it */
}

static void test_seq_wraps(void)
{
  blank_flash();
  prof_store_t s;
  prof_store_init(&s, &OPS, NULL);
  dev_profile_t p = make(11);
  s.seq = 0xFFFFFFFEu; /* as if after four billion saves */
  CHECK(prof_store_put(&s, 1, &p, "w1") == NULL); /* seq 0xFFFFFFFF */
  CHECK(prof_store_put(&s, 1, &p, "w2") == NULL); /* seq 0, newer */
  prof_store_t r;
  prof_store_init(&r, &OPS, NULL);
  char name[PROF_NAME_MAX + 1u];
  CHECK(prof_store_get(&r, 1, NULL, name) && strcmp(name, "w2") == 0);
  CHECK(r.seq == 0u);
}

int main(void)
{
  test_empty_flash();
  test_round_trip_and_power_cycle();
  test_full_profile_and_unlimited();
  test_copies_take_turns();
  test_delete_and_boot();
  test_bad_arguments_change_nothing();
  test_wipe();
  test_power_cut_at_every_point();
  test_ecc_failure_falls_back_to_older_copy();
  test_junk_and_flipped_bits_are_rejected();
  test_seq_wraps();
  if (s_failures) {
    fprintf(stderr, "%d check(s) failed\n", s_failures);
    return 1;
  }
  printf("prof_store: all tests passed (image %u bytes, %u slots)\n", (unsigned)PROF_IMG_BYTES,
         (unsigned)PROF_SLOTS);
  return 0;
}
