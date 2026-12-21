/*
 * dev_prof.c — saved profiles: the board's flash under prof_store.c, the boot
 * profile, and the REPL's `prof` command.
 *
 * Where the two copies live (see prof_store.h for why there are two):
 *
 *   NUCLEO-H533RE  bank 1, sectors 30 and 31 (0x0803C000, 0x0803E000; 8 KB
 *                  each). The firmware runs from bank 1 too, so the CPU
 *                  stalls while one is erased; bank 2 belongs to the flight
 *                  log, which is brought to rest first (one flash controller).
 *   NUCLEO-G071RB  pages 60-61 and 62-63 (0x0801E000, 0x0801F000; 4 KB each),
 *                  the top 8 KB of the 128 KB part.
 *
 * Either way the firmware image must end below the first copy; init checks
 * this and leaves the store unavailable if it does not.
 *
 * Erasing stalls the CPU for tens of milliseconds, so changes to the store
 * are refused while the payload is ENABLING, ENABLED or EXECUTING.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dev_state.h"

#include <stdlib.h>
#include <string.h>

#include "main.h"
#include "prof_store.h"

extern volatile uint32_t g_flash_eccd; /* stm32*_it.c: double-ECC NMIs taken */
extern uint32_t _sidata, _sdata, _edata;

#if defined(STM32H533xx)
#define PROF_BASE       0x0803C000u
#define PROF_COPY_SIZE  FLASH_SECTOR_SIZE /* 8 KB */
#define PROF_SECTOR0    30u               /* bank 1 */
#else
#define PROF_BASE       0x0801E000u
#define PROF_COPY_SIZE  (2u * FLASH_PAGE_SIZE) /* 4 KB */
#define PROF_PAGE0      60u
#endif

_Static_assert(PROF_IMG_BYTES <= PROF_COPY_SIZE, "profile image does not fit one copy");

static prof_store_t s_store;
static const char* s_unavail; /* NULL = usable, else why not */
static uint8_t s_booted;      /* slot applied at power-up, 0 = built-in default */

/* ------------------------------------------------------------------ */
/* Flash                                                               */
/* ------------------------------------------------------------------ */

static uint32_t copy_addr(uint8_t copy, uint32_t off)
{
  return PROF_BASE + (uint32_t)copy * PROF_COPY_SIZE + off;
}

/* One quad-word; false if it failed ECC (the NMI handler counts those). */
static bool fl_read(void* user, uint8_t copy, uint32_t off, uint8_t out[PROF_QW])
{
  (void)user;
  uint32_t before = g_flash_eccd;
  const volatile uint32_t* src = (const volatile uint32_t*)copy_addr(copy, off);
  uint32_t w[4];
  for (unsigned i = 0; i < 4u; i++) w[i] = src[i];
  __DSB();
  if (g_flash_eccd != before) return false;
  memcpy(out, w, PROF_QW);
  return true;
}

#if defined(STM32H533xx)

static void clear_errors(void)
{
  uint32_t err = FLASH_NS->NSSR & FLASH_FLAG_SR_ERRORS;
  if (err) FLASH_NS->NSCCR = err;
}

static bool fl_program(void* user, uint8_t copy, uint32_t off, const uint8_t q[PROF_QW])
{
  (void)user;
  uint32_t w[4]; /* HAL reads the source as words */
  memcpy(w, q, PROF_QW);
  HAL_FLASH_Unlock();
  clear_errors();
  HAL_StatusTypeDef r =
      HAL_FLASH_Program(FLASH_TYPEPROGRAM_QUADWORD, copy_addr(copy, off), (uint32_t)w);
  HAL_FLASH_Lock();
  HAL_ICACHE_Invalidate(); /* the read-back must not hit a cached erased line */
  return r == HAL_OK;
}

static bool fl_erase(void* user, uint8_t copy)
{
  (void)user;
  dev_flog_quiesce(); /* one flash controller: no flight-log erase in flight */
  FLASH_EraseInitTypeDef e = {0};
  e.TypeErase = FLASH_TYPEERASE_SECTORS;
  e.Banks = FLASH_BANK_1;
  e.Sector = PROF_SECTOR0 + copy;
  e.NbSectors = 1;
  uint32_t bad = 0;
  HAL_FLASH_Unlock();
  clear_errors();
  HAL_StatusTypeDef r = HAL_FLASHEx_Erase(&e, &bad);
  HAL_FLASH_Lock();
  HAL_ICACHE_Invalidate();
  return r == HAL_OK;
}

static const char* check_layout(void)
{
  if (READ_BIT(FLASH->OPTSR_CUR, FLASH_OPTSR_SWAP_BANK) != 0u) return "flash banks are swapped";
  uint32_t image_end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
  if (image_end > PROF_BASE) return "firmware image reaches the profile store";
  return NULL;
}

#else /* NUCLEO-G071RB */

static void clear_errors(void)
{
  FLASH->SR = FLASH_SR_ERRORS; /* write-1-to-clear */
}

static bool fl_program(void* user, uint8_t copy, uint32_t off, const uint8_t q[PROF_QW])
{
  (void)user;
  bool ok = true;
  HAL_FLASH_Unlock();
  clear_errors();
  for (unsigned half = 0; half < 2u && ok; half++)
  {
    uint64_t dw;
    memcpy(&dw, q + 8u * half, 8u);
    ok = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, copy_addr(copy, off + 8u * half), dw) ==
         HAL_OK;
  }
  HAL_FLASH_Lock();
  return ok;
}

static bool fl_erase(void* user, uint8_t copy)
{
  (void)user;
  FLASH_EraseInitTypeDef e = {0};
  e.TypeErase = FLASH_TYPEERASE_PAGES;
  e.Banks = FLASH_BANK_1;
  e.Page = PROF_PAGE0 + 2u * copy;
  e.NbPages = 2;
  uint32_t bad = 0;
  HAL_FLASH_Unlock();
  clear_errors();
  HAL_StatusTypeDef r = HAL_FLASHEx_Erase(&e, &bad);
  HAL_FLASH_Lock();
  return r == HAL_OK;
}

static const char* check_layout(void)
{
  uint32_t image_end = (uint32_t)&_sidata + ((uint32_t)&_edata - (uint32_t)&_sdata);
  if (image_end > PROF_BASE) return "firmware image reaches the profile store";
  return NULL;
}

#endif

static const prof_flash_ops_t s_ops = {fl_read, fl_program, fl_erase};

/* ------------------------------------------------------------------ */
/* Boot                                                                */
/* ------------------------------------------------------------------ */

void dev_prof_boot(dev_profile_t* p)
{
  dev_config_defaults(p);
  s_booted = 0;
  s_unavail = check_layout();
  if (s_unavail)
  {
    dev_log("profile store unavailable: %s; using the built-in default", s_unavail);
    return;
  }
  prof_store_init(&s_store, &s_ops, NULL);
  uint8_t n = prof_store_boot(&s_store);
  if (n == PROF_BOOT_NONE) return;

  dev_profile_t saved;
  char name[PROF_NAME_MAX + 1u];
  const char* err = "slot does not decode";
  if (prof_store_get(&s_store, n, &saved, name) && dev_config_validate(&saved, &err))
  {
    *p = saved;
    s_booted = n;
    dev_log("boot profile: slot %u%s%s (%u precondition(s))", n, name[0] ? " " : "", name,
            saved.n);
  }
  else
    dev_log("boot profile slot %u not loaded (%s); using the built-in default", n, err);
}

/* ------------------------------------------------------------------ */
/* REPL                                                                */
/* ------------------------------------------------------------------ */

static bool parse_slot(const char* s, uint8_t* out)
{
  char* end = NULL;
  unsigned long v = strtoul(s, &end, 10);
  if (end == s || *end != '\0' || v < 1u || v > PROF_SLOTS) return false;
  *out = (uint8_t)v;
  return true;
}

/* The store stalls the CPU while it erases: not while the payload is armed. */
static bool busy_armed(void)
{
  switch (g_act.state)
  {
    case APEX_ACTIVATION_STATE_ENABLING:
    case APEX_ACTIVATION_STATE_ENABLED:
    case APEX_ACTIVATION_STATE_EXECUTING:
      vcp("?? not while %s: disarm first (a save stalls the CPU)\r\n",
          dev_act_state_name(g_act.state));
      return true;
    default:
      return false;
  }
}

static void print_act(uint8_t act)
{
  if (act == APEX_ACT_ACTIVATIONS_UNLIMITED) vcp("act=inf");
  else vcp("act=%-3u", act);
}

static void list(void)
{
  uint8_t boot = prof_store_boot(&s_store);
  vcp("profile store: %u of %u slots used; at power-up: ", prof_store_count(&s_store),
      (unsigned)PROF_SLOTS);
  if (boot == PROF_BOOT_NONE) vcp("built-in default\r\n");
  else vcp("slot %u\r\n", boot);
  for (uint8_t n = 1; n <= PROF_SLOTS; n++)
  {
    dev_profile_t p;
    char name[PROF_NAME_MAX + 1u];
    vcp(" %c %u  ", n == boot ? '*' : ' ', n);
    if (!prof_store_used(&s_store, n)) vcp("-\r\n");
    else if (!prof_store_get(&s_store, n, &p, name)) vcp("(does not decode)\r\n");
    else
    {
      vcp("%-15s %2u pre  ", name[0] ? name : "(unnamed)", p.n);
      print_act(p.activations);
      vcp("  exec=%u enable=%u disable=%u\r\n", p.exec_ms, p.enable_ms, p.disable_ms);
    }
  }
  if (s_store.copy_state[0] == PROF_COPY_BAD || s_store.copy_state[1] == PROF_COPY_BAD)
    vcp("  (one flash copy is damaged or out of date; the next save replaces it)\r\n");
}

static void done(const char* err, const char* what)
{
  if (err) vcp("?? %s; nothing changed\r\n", err);
  else vcp("%s\r\n", what);
}

/* Stage slot n; true if it loaded and validates. */
static bool stage_slot(uint8_t n)
{
  dev_profile_t p;
  const char* err = "";
  if (!prof_store_get(&s_store, n, &p, NULL))
  {
    vcp("?? slot %u is empty\r\n", n);
    return false;
  }
  if (!dev_config_validate(&p, &err))
  {
    vcp("?? slot %u: %s\r\n", n, err);
    return false;
  }
  g_staged = p;
  return true;
}

static void usage(void)
{
  vcp("?? usage: prof [list | show <n> | save <n> [name] | load <n> | use <n> |"
      " boot <n|off> | del <n> | wipe]  (n = 1..%u)\r\n",
      (unsigned)PROF_SLOTS);
}

void dev_prof_cmd(int argc, char* argv[])
{
  if (s_unavail)
  {
    vcp("?? profile store unavailable: %s\r\n", s_unavail);
    return;
  }
  const char* sub = argc >= 2 ? argv[1] : "list";
  uint8_t n = 0;
  bool has_n = argc >= 3 && parse_slot(argv[2], &n);

  if (strcmp(sub, "list") == 0 && argc <= 2) list();
  else if (strcmp(sub, "show") == 0 && argc == 3 && has_n)
  {
    dev_profile_t p;
    char which[8] = "slot";
    which[4] = (char)('0' + n);
    which[5] = '\0';
    if (prof_store_get(&s_store, n, &p, NULL)) dev_config_print(which, &p);
    else vcp("?? slot %u is empty\r\n", n);
  }
  else if (strcmp(sub, "save") == 0 && (argc == 3 || argc == 4) && has_n)
  {
    const char* name = argc == 4 ? argv[3] : "";
    if (name[0] && !prof_store_name_ok(name))
    {
      vcp("?? name: 1..%u of letters, digits, _ - .\r\n", (unsigned)PROF_NAME_MAX);
      return;
    }
    if (busy_armed()) return;
    if (dev_config_dirty())
      vcp("note: saving the ACTIVE profile; staged edits are not saved (apply first)\r\n");
    done(prof_store_put(&s_store, n, &g_active, name), "saved");
  }
  else if (strcmp(sub, "load") == 0 && argc == 3 && has_n)
  {
    if (stage_slot(n))
    {
      vcp("slot %u staged; `apply` to use it\r\n", n);
      dev_config_print("active", &g_active);
      dev_config_print("staged", &g_staged);
    }
  }
  else if (strcmp(sub, "use") == 0 && argc == 3 && has_n)
  {
    if (stage_slot(n))
    {
      g_active = g_staged;
      dev_app_rebuild();
      vcp("slot %u applied: %u precondition(s); re-enumerating\r\n", n, g_active.n);
      dev_config_print("active", &g_active);
    }
  }
  else if (strcmp(sub, "boot") == 0 && argc == 3)
  {
    if (strcmp(argv[2], "off") == 0) n = PROF_BOOT_NONE;
    else if (!has_n)
    {
      usage();
      return;
    }
    if (busy_armed()) return;
    done(prof_store_set_boot(&s_store, n),
         n ? "boot slot set (takes effect at the next power-up or reboot)"
           : "boot slot cleared: the built-in default at power-up");
  }
  else if (strcmp(sub, "del") == 0 && argc == 3 && has_n)
  {
    if (busy_armed()) return;
    done(prof_store_del(&s_store, n), "deleted");
  }
  else if (strcmp(sub, "wipe") == 0 && argc == 2)
  {
    if (busy_armed()) return;
    done(prof_store_wipe(&s_store), "profile store erased");
  }
  else usage();
}

void dev_prof_status_line(void)
{
  if (s_unavail)
  {
    vcp("profiles: store unavailable (%s)\r\n", s_unavail);
    return;
  }
  vcp("profiles: %u saved; booted ", prof_store_count(&s_store));
  if (s_booted) vcp("slot %u", s_booted);
  else vcp("built-in default");
  uint8_t boot = prof_store_boot(&s_store);
  if (boot != s_booted)
  {
    if (boot) vcp(" (next power-up: slot %u)", boot);
    else vcp(" (next power-up: built-in default)");
  }
  vcp("\r\n");
}
