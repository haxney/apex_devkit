/*
 * dev_repl.c — VCP output, the REPL, and monitor mode (`mon on`) for the
 * reference device (USART2 / ST-Link VCP). Prompt, async bracket and '#'
 * records follow the host emulator's REPL; see reference_device/README.md.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dev_state.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "adc.h"
#include "main.h"
#include "prof_store.h"
#include "usart.h"

#define REPL_RX_RING_LEN 256u
#define REPL_LINE_MAX    160u
#define MAX_ARGS         14
#define AN_DELTA_MV      50u

static uint8_t s_repl_rx[REPL_RX_RING_LEN] __attribute__((aligned(4)));
static volatile uint16_t s_repl_rx_head;
static uint16_t s_repl_rx_tail;
static char s_line[REPL_LINE_MAX];
static uint16_t s_line_len;

static bool s_mon_on;
static bool s_diag_on;
static uint32_t s_diag_ms;

/* Monitor RX frame accumulator. */
static uint8_t s_mon_rx_buf[APEX_MAX_ENCODED_FRAME_LENGTH];
static uint16_t s_mon_rx_len;
static bool s_mon_rx_ovf;
static bool s_mon_rx_synced = true; /* raw RX stream is on a frame boundary */

/* ======================================================================== */
/* VCP output                                                                */
/* ======================================================================== */

void vcp_bytes(const char* s, uint16_t n)
{
  HAL_UART_Transmit(&huart2, (uint8_t*)s, n, 50);
}

static void vcp_v(const char* fmt, va_list ap)
{
  char buf[160];
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  if (n <= 0) return;
  if ((size_t)n >= sizeof(buf)) n = (int)sizeof(buf) - 1;
  vcp_bytes(buf, (uint16_t)n);
}

static void vcp_puts(const char* s)
{
  vcp_bytes(s, (uint16_t)strlen(s));
}

void vcp(const char* fmt, ...)
{
  va_list ap;
  va_start(ap, fmt);
  vcp_v(fmt, ap);
  va_end(ap);
}

/* Bracket for unsolicited output: wipe the "apex> <partial>" row, print,
 * then redraw the prompt and the half-typed input. */
static void async_begin(void)
{
  vcp_bytes("\r\033[K", 4);
}

static void async_end(void)
{
  vcp_bytes("apex> ", 6);
  if (s_line_len) vcp_bytes(s_line, s_line_len);
}

void dev_log(const char* fmt, ...)
{
  va_list ap;
  async_begin();
  vcp_bytes("[apex_dev] ", 11);
  va_start(ap, fmt);
  vcp_v(fmt, ap);
  va_end(ap);
  vcp_bytes("\r\n", 2);
  async_end();
}

/* ======================================================================== */
/* Monitor mode                                                              */
/* ======================================================================== */

void dev_mon_rx_reset(void)
{
  s_mon_rx_len = 0;
  s_mon_rx_ovf = false;
  s_mon_rx_synced = false;
}

static void mon_emit_hex(const char* tag, const uint8_t* p, size_t n)
{
  static const char hexd[] = "0123456789abcdef";
  char chunk[64];
  async_begin();
  vcp_bytes(tag, 4);
  while (n)
  {
    size_t take = (n > sizeof chunk / 2u) ? sizeof chunk / 2u : n;
    for (size_t i = 0; i < take; i++)
    {
      chunk[2u * i] = hexd[p[i] >> 4];
      chunk[2u * i + 1u] = hexd[p[i] & 0x0Fu];
    }
    vcp_bytes(chunk, (uint16_t)(2u * take));
    p += take;
    n -= take;
  }
  vcp_bytes("\r\n", 2);
  async_end();
}

/* Accumulate raw RX bytes to the 0x00 delimiter, then emit. With the monitor
 * off only the frame boundary is tracked, so `mon on` between frames reports
 * the very next frame; `mon on` mid-frame (or after a discard) drops bytes
 * until the next delimiter. */
void dev_mon_rx_bytes(const uint8_t* p, size_t n)
{
  if (!s_mon_on)
  {
    if (n) s_mon_rx_synced = (p[n - 1u] == 0u);
    return;
  }
  for (size_t i = 0; i < n; i++)
  {
    uint8_t c = p[i];
    if (!s_mon_rx_synced)
    {
      if (c == 0u) s_mon_rx_synced = true;
      continue;
    }
    if (c != 0u)
    {
      if (s_mon_rx_len < sizeof s_mon_rx_buf) s_mon_rx_buf[s_mon_rx_len++] = c;
      else s_mon_rx_ovf = true;
      continue;
    }
    if (!s_mon_rx_ovf && s_mon_rx_len) mon_emit_hex("#RX ", s_mon_rx_buf, s_mon_rx_len);
    s_mon_rx_len = 0;
    s_mon_rx_ovf = false;
  }
}

/* The library's frame includes the trailing 0x00; strip it to match #RX. */
void dev_mon_tx_frame(const uint8_t* bytes, size_t n)
{
  if (!s_mon_on) return;
  size_t body = (n && bytes[n - 1u] == 0u) ? n - 1u : n;
  if (body) mon_emit_hex("#TX ", bytes, body);
}

typedef struct {
  uint8_t link, id, state, rem, trig, n, pin3, pin4, dirty, hs_seen, flight, warn, mute;
  uint16_t fault;
  uint16_t mass; /* grams, as DEVICE_INFO / PHYS_INFO declare it */
  uint8_t pre[DEV_MAX_PRECOND];
} mon_state_t;

static mon_state_t s_mon_last;
static uint16_t s_mon_last_mv;
static uint32_t s_mon_an_ms;

static void mon_snapshot(mon_state_t* s)
{
  memset(s, 0, sizeof *s);
  s->link = (uint8_t)apex_device_link_state(&g_dev);
  s->id = apex_device_get_id(&g_dev);
  s->state = (uint8_t)g_act.state;
  s->rem = g_act.activations_remaining;
  s->trig = g_act.last_trigger_source;
  s->fault = g_act.fault_flags;
  s->n = g_active.n;
  memcpy(s->pre, g_act.precondition_states, g_active.n);
  s->pin3 = dev_app_pin_level(APEX_ACTIVATION_GPIO_PIN3) ? 1u : 0u;
  s->pin4 = dev_app_pin_level(APEX_ACTIVATION_GPIO_PIN4) ? 1u : 0u;
  s->dirty = dev_config_dirty() ? 1u : 0u;
  s->hs_seen = g_host_state_seen ? 1u : 0u;
  s->flight = g_host_flight;
  s->warn = g_host_warn;
  s->mute = g_tx_mute ? 1u : 0u;
  s->mass = g_dev.phys.mass_grams;
}

/* One `#DS` line, unbracketed. `pre` is one digit per precondition ("-" if
 * none); `flight=-` until a HOST_STATE has arrived this session. */
static void mon_emit_state(const mon_state_t* s)
{
  char pre[DEV_MAX_PRECOND + 1u];
  for (uint8_t i = 0; i < s->n; i++) pre[i] = (char)('0' + (s->pre[i] & 3u));
  pre[s->n] = '\0';
  vcp("#DS link=%u id=%u state=%u rem=%u fault=%04x trig=%u pre=%s pin3=%u pin4=%u ",
      s->link, s->id, s->state, s->rem, s->fault, s->trig, s->n ? pre : "-", s->pin3, s->pin4);
  if (s->hs_seen) vcp("flight=%u warn=%02x ", s->flight, s->warn);
  else vcp("flight=- warn=00 ");
  vcp("dirty=%u mute=%u mass=%u\r\n", s->dirty, s->mute, s->mass);
}

static void mon_emit_hello(void)
{
  vcp("#MON %s role=device board=%s proto=1 maxenc=%u\r\n", s_mon_on ? "on" : "off",
      DEV_APP_BOARD_TAG, (unsigned)APEX_MAX_ENCODED_FRAME_LENGTH);
}

static void mon_tick(uint32_t now_ms)
{
  if (!s_mon_on) return;
  mon_state_t now;
  mon_snapshot(&now);
  if (memcmp(&now, &s_mon_last, sizeof now) != 0)
  {
    s_mon_last = now;
    async_begin();
    mon_emit_state(&now);
    async_end();
  }
  uint16_t mv = g_adc_mv;
  uint16_t delta = (mv > s_mon_last_mv) ? (uint16_t)(mv - s_mon_last_mv)
                                        : (uint16_t)(s_mon_last_mv - mv);
  if (delta >= AN_DELTA_MV && (uint32_t)(now_ms - s_mon_an_ms) >= 1000u)
  {
    s_mon_an_ms = now_ms;
    s_mon_last_mv = mv;
    async_begin();
    vcp("#AN mv=%u\r\n", mv);
    async_end();
  }
}

/* ======================================================================== */
/* Parsing helpers                                                           */
/* ======================================================================== */

static bool parse_u32(const char* s, uint32_t* out)
{
  if (!s || !*s) return false;
  uint32_t v = 0;
  for (const char* p = s; *p; p++)
  {
    if (*p < '0' || *p > '9') return false;
    if (v > 400000000u) return false;
    v = v * 10u + (uint32_t)(*p - '0');
  }
  *out = v;
  return true;
}

static bool parse_hex16(const char* s, uint16_t* out)
{
  if (!s || !*s) return false;
  if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
  if (!*s) return false;
  uint32_t v = 0;
  uint8_t n = 0;
  for (const char* p = s; *p; p++, n++)
  {
    uint8_t d;
    if (*p >= '0' && *p <= '9') d = (uint8_t)(*p - '0');
    else if (*p >= 'a' && *p <= 'f') d = (uint8_t)(*p - 'a' + 10);
    else if (*p >= 'A' && *p <= 'F') d = (uint8_t)(*p - 'A' + 10);
    else return false;
    if (n >= 4) return false;
    v = (v << 4) | d;
  }
  *out = (uint16_t)v;
  return true;
}

static int tokenize(char* line, char* argv[], int max)
{
  int argc = 0;
  char* p = line;
  while (*p && argc < max)
  {
    while (*p == ' ' || *p == '\t') p++;
    if (!*p) break;
    argv[argc++] = p;
    while (*p && *p != ' ' && *p != '\t') p++;
    if (*p) *p++ = '\0';
  }
  return argc;
}

static bool parse_precond_idx(const char* s, const dev_profile_t* p, uint8_t* out)
{
  uint32_t v;
  if (!parse_u32(s, &v) || v >= p->n) return false;
  *out = (uint8_t)v;
  return true;
}

/* ======================================================================== */
/* Reporting                                                                 */
/* ======================================================================== */

static const char* link_name(uint8_t l)
{
  static const char* const names[] = {"DISCOVERING", "PROVISIONAL", "CONNECTED", "REJECTED",
                                      "INCOMPATIBLE"};
  return (l < 5u) ? names[l] : "?";
}

static const char* precond_name(uint8_t s)
{
  static const char* const names[] = {"NotStarted", "Running", "Valid", "Failed"};
  return (s < 4u) ? names[s] : "?";
}

static void print_help(void)
{
  vcp_puts("commands:\r\n"
      "  help | status                 this list | link, state, preconditions, pins\r\n");
  vcp_puts("  pre                           list the active profile (and staged edits)\r\n"
      "  pre add <label> [k=v ..]      stage a new precondition\r\n");
  vcp_puts("  pre set <i> [k=v ..]          stage changes to precondition i\r\n"
      "  pre del <i> | pre clear       stage a removal\r\n");
  vcp_puts("      keys: label=<1-4 chars> src=timer|gpio|manual ms=<n> pin=3|4 level=hi|lo\r\n"
      "            start=auto|host cond=<name> param=<n> auto=0|1\r\n");
  vcp_puts("      cond: none gnd throttle flying flying_timer hover alt_above alt_below\r\n"
      "            gps_fix custom\r\n");
  vcp("  preset <%s>\r\n", dev_config_preset_names());
  vcp_puts("  set <act|exec|enable|disable> <n>   stage budget (1..254|inf) / durations in ms\r\n"
      "  apply | revert                activate / discard the staged profile\r\n");
  vcp_puts("  start <i> | pass <i> | fail <i>     drive precondition i locally\r\n"
      "  trig [src]                    fire a trigger source (default 1 = button)\r\n");
  vcp_puts("  disarm                        device-initiated SET_DISABLE\r\n"
      "  fault [hex]                   latch fault flags (default 10 = INTERNAL_ERROR)\r\n");
  vcp_puts("  rearm                         fresh activation state, same profile (re-enumerates)\r\n"
      "  reenum                        announce RESET_REQUEST; state survives\r\n");
  vcp_puts("  uart swap <on|off>            swap the APEX UART TX/RX pins (straight-through cable)\r\n");
  vcp_puts("                                (H533: or a jumper on CN10-19/20 at power-up)\r\n");
  vcp_puts("  txmute <on|off>               test hook: stop transmitting on the APEX UART\r\n"
      "  ackdrop <n>                   test hook: drop the next n activation ACKs\r\n");
  vcp_puts("  mass [<g> [live]]             show / set the DEVICE_INFO mass (1..65535 g);\r\n"
      "                                re-enumerates a live session; `live` = PHYS_INFO\r\n");
  vcp_puts("  prof [list]                   saved profiles in flash (8 slots; * = power-up)\r\n"
      "  prof show <n> | load <n>      print slot n | stage it (then `apply`)\r\n"
      "  prof use <n>                  stage and apply slot n in one step\r\n");
  vcp_puts("  prof save <n> [name]          save the ACTIVE profile in slot n\r\n"
      "  prof boot <n|off>             slot applied at power-up (off = built-in default)\r\n"
      "  prof del <n> | prof wipe      empty slot n | erase every slot\r\n");
  vcp_puts("  reboot                        MCU reset (back to the power-up profile)\r\n"
      "  diag [on|off]                 link counters: one-shot, or a 1 Hz print\r\n");
  vcp_puts("  mon <on|off|status>           machine-readable records for the PC dashboard\r\n"
      "  fwcrc <bytes>                 CRC-32 of the first <bytes> of program flash\r\n"
      "                                (apex_bringup: is this build already flashed?)\r\n");
  vcp_puts("  flog [status|on|off|dump|erase]   flight log in flash (H533): APEX traffic\r\n"
      "                                recorded with no PC attached; read it out after landing;\r\n"
      "                                when full the oldest is written over. `flog fill <KB>`:\r\n"
      "                                test aid, pushes PAD through the ring to make it wrap\r\n");
}

static void print_diag(void)
{
  vcp("[diag] link=%s apex_rx=%lu rx_err=%lu apex_tx=%lu tx_fail=%lu swap=%u mv=%u adc=%s\r\n",
      link_name((uint8_t)apex_device_link_state(&g_dev)), (unsigned long)g_apex_rx_total,
      (unsigned long)g_apex_rx_errs, (unsigned long)g_apex_tx_total,
      (unsigned long)g_apex_tx_fail, dev_app_uart_swapped() ? 1u : 0u, g_adc_mv,
      adc_ready() ? "ok" : "off");
  int j = dev_app_swap_jumper();
  if (j >= 0) vcp("[diag] swap jumper (CN10-19/20) %s now\r\n", j ? "fitted" : "not fitted");
}

static void print_status(void)
{
  uint8_t link = (uint8_t)apex_device_link_state(&g_dev);
  vcp("device: board=%s link=%s id=%u class_ver=%u\r\n", DEV_APP_BOARD_TAG, link_name(link),
      apex_device_get_id(&g_dev), apex_device_selected_class_version(&g_dev));
  if (g_act.activations_remaining == APEX_ACT_ACTIVATIONS_UNLIMITED)
    vcp("activation: state=%s remaining=inf", dev_act_state_name(g_act.state));
  else
    vcp("activation: state=%s remaining=%u", dev_act_state_name(g_act.state),
        g_act.activations_remaining);
  vcp(" fault=0x%04x last_trigger=%u preconds=%u\r\n", g_act.fault_flags,
      g_act.last_trigger_source, g_active.n);
  for (uint8_t i = 0; i < g_active.n; i++)
    vcp("  p%u %-4s %s\r\n", i, g_active.pre[i].label,
        precond_name(g_act.precondition_states[i]));
  vcp("mass: %u g (DEVICE_INFO / PHYS_INFO)\r\n", g_dev.phys.mass_grams);
  vcp("pins: pin3=%u pin4=%u  motor-current=%u mV (adc %s)\r\n",
      dev_app_pin_level(APEX_ACTIVATION_GPIO_PIN3) ? 1u : 0u,
      dev_app_pin_level(APEX_ACTIVATION_GPIO_PIN4) ? 1u : 0u, g_adc_mv,
      adc_ready() ? "ok" : "off");
  if (g_host_state_seen) vcp("host: flight=%u warn=0x%02x\r\n", g_host_flight, g_host_warn);
  else vcp("host: no HOST_STATE this session\r\n");
  vcp("profile: %s  mon=%s\r\n", dev_config_dirty() ? "staged edits pending `apply`" : "clean",
      s_mon_on ? "on" : "off");
  dev_flog_status_line();
  dev_prof_status_line();
}

static void print_profiles(void)
{
  dev_config_print("active", &g_active);
  if (dev_config_dirty()) dev_config_print("staged", &g_staged);
}

/* ======================================================================== */
/* Commands                                                                  */
/* ======================================================================== */

static void cmd_pre(int argc, char* argv[])
{
  const char* err = "";
  if (argc == 1)
  {
    print_profiles();
    return;
  }
  if (strcmp(argv[1], "add") == 0 && argc >= 3)
  {
    if (g_staged.n >= DEV_MAX_PRECOND)
    {
      vcp("?? profile is full (%u preconditions)\r\n", (unsigned)DEV_MAX_PRECOND);
      return;
    }
    /* A bare first word is the label; defaults are a host-started 500 ms timer. */
    dev_precond_cfg_t pc;
    memset(&pc, 0, sizeof pc);
    pc.src = DEV_SRC_TIMER;
    pc.ms = 500;
    pc.pin = APEX_ACTIVATION_GPIO_PIN3;
    pc.active_high = true;
    int first = 2;
    char label_kv[8 + DEV_LABEL_MAX + 8];
    char* label_argv[1] = {label_kv};
    if (strchr(argv[2], '=') == NULL)
    {
      snprintf(label_kv, sizeof label_kv, "label=%.8s", argv[2]);
      if (!dev_config_parse_pre(&pc, 1, label_argv, &err))
      {
        vcp("?? %s\r\n", err);
        return;
      }
      first = 3;
    }
    if (!dev_config_parse_pre(&pc, argc - first, &argv[first], &err))
    {
      vcp("?? %s\r\n", err);
      return;
    }
    if (pc.label[0] == '\0')
    {
      vcp("?? pre add needs a label\r\n");
      return;
    }
    g_staged.pre[g_staged.n++] = pc;
  }
  else if (strcmp(argv[1], "set") == 0 && argc >= 4)
  {
    uint8_t i;
    if (!parse_precond_idx(argv[2], &g_staged, &i))
    {
      vcp("?? no staged precondition %s\r\n", argv[2]);
      return;
    }
    dev_precond_cfg_t pc = g_staged.pre[i];
    if (!dev_config_parse_pre(&pc, argc - 3, &argv[3], &err))
    {
      vcp("?? %s\r\n", err);
      return;
    }
    g_staged.pre[i] = pc;
  }
  else if (strcmp(argv[1], "del") == 0 && argc == 3)
  {
    uint8_t i;
    if (!parse_precond_idx(argv[2], &g_staged, &i))
    {
      vcp("?? no staged precondition %s\r\n", argv[2]);
      return;
    }
    for (uint8_t k = i; k + 1u < g_staged.n; k++) g_staged.pre[k] = g_staged.pre[k + 1u];
    g_staged.n--;
    memset(&g_staged.pre[g_staged.n], 0, sizeof g_staged.pre[0]);
  }
  else if (strcmp(argv[1], "clear") == 0 && argc == 2)
  {
    g_staged.n = 0;
    memset(g_staged.pre, 0, sizeof g_staged.pre);
  }
  else
  {
    vcp("?? usage: pre | pre add <label> [k=v ..] | pre set <i> [k=v ..] | pre del <i> | pre clear\r\n");
    return;
  }
  print_profiles();
}

static void cmd_set(int argc, char* argv[])
{
  uint32_t v = 0;
  if (argc != 3)
  {
    vcp("?? usage: set <act|exec|enable|disable> <n>\r\n");
    return;
  }
  if (strcmp(argv[1], "act") == 0)
  {
    if (strcmp(argv[2], "inf") == 0) v = APEX_ACT_ACTIVATIONS_UNLIMITED;
    else if (!parse_u32(argv[2], &v) || v < 1u || v > 254u)
    {
      vcp("?? act: 1..254 or inf\r\n");
      return;
    }
    g_staged.activations = (uint8_t)v;
  }
  else if (!parse_u32(argv[2], &v) || v > 60000u)
  {
    vcp("?? duration: 0..60000 ms\r\n");
    return;
  }
  else if (strcmp(argv[1], "exec") == 0) g_staged.exec_ms = (uint16_t)v;
  else if (strcmp(argv[1], "enable") == 0) g_staged.enable_ms = (uint16_t)v;
  else if (strcmp(argv[1], "disable") == 0) g_staged.disable_ms = (uint16_t)v;
  else
  {
    vcp("?? usage: set <act|exec|enable|disable> <n>\r\n");
    return;
  }
  print_profiles();
}

/* `mass [<g> [live]]`: the payload mass declared in DEVICE_INFO (§3.2.1).
 * Plain form: store it (DEVICE_INFO is built from g_dev.phys on every send)
 * and, if a host holds a session, re-enumerate so it reads a fresh
 * DEVICE_INFO. `live`: CONNECTED only, an in-flight PHYS_INFO update (§3.2.10)
 * with no re-enumeration. Not saved: `reboot` restores APP_MASS_GRAMS. */
static void cmd_mass(int argc, char* argv[])
{
  if (argc == 1)
  {
    vcp("mass=%u g\r\n", g_dev.phys.mass_grams);
    return;
  }
  uint32_t g = 0;
  bool live = (argc == 3 && strcmp(argv[2], "live") == 0);
  if (argc > 3 || (argc == 3 && !live) || !parse_u32(argv[1], &g))
  {
    vcp("?? usage: mass [<grams> [live]]\r\n");
    return;
  }
  if (g == 0u || g > 65535u)
  {
    vcp("?? mass must be 1..65535 g (0 is not allowed: it means \"no mass\")\r\n");
    return;
  }
  apex_device_link_state_t link = apex_device_link_state(&g_dev);
  if (live)
  {
    if (link != APEX_DEVICE_STATE_CONNECTED)
    {
      vcp("?? `mass <g> live` needs a CONNECTED link; use `mass <g>`\r\n");
      return;
    }
    apex_phys_t p = g_dev.phys;
    p.mass_grams = (uint16_t)g;
    apex_status_t st = apex_device_send_phys_update(&g_dev, &p);
    if (st != APEX_OK)
    {
      vcp("?? PHYS_INFO update refused (status %d: at most 2/s, one awaiting PHYS_ACK)\r\n",
          (int)st);
      return;
    }
    g_dev.cfg.mass_grams = (uint16_t)g;
    vcp("mass=%u g: PHYS_INFO update sent\r\n", (unsigned)g);
    return;
  }
  g_dev.cfg.mass_grams = (uint16_t)g;
  g_dev.phys.mass_grams = (uint16_t)g;
  if (link == APEX_DEVICE_STATE_PROVISIONAL || link == APEX_DEVICE_STATE_CONNECTED)
  {
    bool ok = apex_device_request_reenumeration(&g_dev) == APEX_OK;
    vcp("mass=%u g: %s\r\n", (unsigned)g,
        ok ? "re-enumerating so the host reads a fresh DEVICE_INFO" : "?? re-enumeration refused");
  }
  else
  {
    vcp("mass=%u g: the next DEVICE_INFO carries it\r\n", (unsigned)g);
  }
}

static void cmd_precond_drive(int argc, char* argv[])
{
  uint8_t i;
  if (argc != 2 || !parse_precond_idx(argv[1], &g_active, &i))
  {
    vcp("?? usage: %s <precondition index 0..%u>\r\n", argv[0],
        g_active.n ? (unsigned)(g_active.n - 1u) : 0u);
    return;
  }
  apex_status_t r;
  if (argv[0][0] == 's') r = apex_activation_device_precondition_start(&g_act, i);
  else if (argv[0][0] == 'p') r = apex_activation_device_precondition_pass(&g_act, i);
  else r = apex_activation_device_precondition_fail(&g_act, i);
  if (r != APEX_OK) vcp("?? precondition %u is already latched Valid\r\n", i);
  else vcp("ok\r\n");
}

static void dispatch_line(char* line)
{
  char* argv[MAX_ARGS];
  int argc = tokenize(line, argv, MAX_ARGS);
  if (argc == 0) return;
  const char* c = argv[0];

  if (strcmp(c, "help") == 0 || strcmp(c, "?") == 0) print_help();
  else if (strcmp(c, "status") == 0) print_status();
  else if (strcmp(c, "pre") == 0) cmd_pre(argc, argv);
  else if (strcmp(c, "set") == 0) cmd_set(argc, argv);
  else if (strcmp(c, "preset") == 0)
  {
    if (argc != 2 || !dev_config_preset(&g_staged, argv[1]))
      vcp("?? usage: preset <%s>\r\n", dev_config_preset_names());
    else
      print_profiles();
  }
  else if (strcmp(c, "apply") == 0)
  {
    const char* err = "";
    if (!dev_config_validate(&g_staged, &err)) vcp("?? %s\r\n", err);
    else
    {
      g_active = g_staged;
      dev_app_rebuild();
      vcp("applied: %u precondition(s); re-enumerating\r\n", g_active.n);
      print_profiles();
    }
  }
  else if (strcmp(c, "revert") == 0)
  {
    g_staged = g_active;
    print_profiles();
  }
  else if (strcmp(c, "start") == 0 || strcmp(c, "pass") == 0 || strcmp(c, "fail") == 0)
    cmd_precond_drive(argc, argv);
  else if (strcmp(c, "trig") == 0)
  {
    uint32_t src = 1;
    if (argc > 2 || (argc == 2 && !parse_u32(argv[1], &src)) || src > 255u)
      vcp("?? usage: trig [source index]\r\n");
    else
    {
      apex_status_t r = apex_activation_device_trigger(&g_act, (uint8_t)src);
      if (r == APEX_OK) vcp("ok\r\n");
      else if (r == APEX_ERR_BAD_STATE)
        vcp("?? not ENABLED (state %s)\r\n", dev_act_state_name(g_act.state));
      else vcp("?? no trigger source %lu\r\n", (unsigned long)src);
    }
  }
  else if (strcmp(c, "disarm") == 0)
  {
    if (apex_activation_device_disable(&g_act) == APEX_OK) vcp("ok\r\n");
    else vcp("?? nothing to disarm (state %s)\r\n", dev_act_state_name(g_act.state));
  }
  else if (strcmp(c, "fault") == 0)
  {
    uint16_t flags = APEX_ACT_FAULT_INTERNAL_ERROR;
    if (argc > 2 || (argc == 2 && !parse_hex16(argv[1], &flags)) || flags == 0u)
      vcp("?? usage: fault [hex flags]\r\n");
    else
    {
      apex_activation_device_fault(&g_act, flags);
      vcp("ok (rearm to clear)\r\n");
    }
  }
  else if (strcmp(c, "rearm") == 0)
  {
    dev_app_rebuild();
    vcp("rearmed: fresh activation state; re-enumerating\r\n");
  }
  else if (strcmp(c, "mass") == 0) cmd_mass(argc, argv);
  else if (strcmp(c, "flog") == 0) dev_flog_cmd(argc, argv);
  else if (strcmp(c, "prof") == 0) dev_prof_cmd(argc, argv);
  else if (strcmp(c, "reenum") == 0)
  {
    if (apex_device_request_reenumeration(&g_dev) == APEX_OK) vcp("ok\r\n");
    else vcp("?? no session to re-enumerate\r\n");
  }
  else if (strcmp(c, "reboot") == 0)
  {
    vcp("rebooting\r\n");
    HAL_Delay(20);
    HAL_NVIC_SystemReset();
  }
  else if (strcmp(c, "diag") == 0)
  {
    if (argc == 1) print_diag();
    else if (strcmp(argv[1], "on") == 0) s_diag_on = true;
    else if (strcmp(argv[1], "off") == 0) s_diag_on = false;
    else vcp("?? usage: diag [on|off]\r\n");
  }
  else if (strcmp(c, "uart") == 0)
  {
    bool on = (argc == 3 && strcmp(argv[2], "on") == 0);
    if (argc != 3 || strcmp(argv[1], "swap") != 0 || (!on && strcmp(argv[2], "off") != 0))
      vcp("?? usage: uart swap <on|off>\r\n");
    else
      vcp(dev_app_uart_swap(on) ? "APEX UART TX/RX %s\r\n" : "?? UART re-init failed (%s)\r\n",
          on ? "swapped" : "normal");
  }
  else if (strcmp(c, "txmute") == 0)
  {
    bool on = (argc == 2 && strcmp(argv[1], "on") == 0);
    if (argc != 2 || (!on && strcmp(argv[1], "off") != 0)) vcp("?? usage: txmute <on|off>\r\n");
    else
    {
      g_tx_mute = on;
      vcp("APEX TX %s\r\n", on ? "muted" : "live");
    }
  }
  else if (strcmp(c, "ackdrop") == 0)
  {
    uint32_t n = 0;
    if (argc != 2 || !parse_u32(argv[1], &n) || n > 255u) vcp("?? usage: ackdrop <0..255>\r\n");
    else
    {
      g_ack_drop = (uint8_t)n;
      vcp("dropping the next %u ACK(s)\r\n", g_ack_drop);
    }
  }
  else if (strcmp(c, "mon") == 0)
  {
    if (argc == 2 && strcmp(argv[1], "on") == 0)
    {
      s_mon_on = true;
      s_mon_rx_len = 0;   /* s_mon_rx_synced is kept: see dev_mon_rx_bytes */
      s_mon_rx_ovf = false;
      mon_snapshot(&s_mon_last);
      s_mon_last_mv = g_adc_mv;
      mon_emit_hello();
      mon_emit_state(&s_mon_last);
      vcp("#AN mv=%u\r\n", g_adc_mv);
      print_profiles();
    }
    else if (argc == 2 && strcmp(argv[1], "off") == 0)
    {
      s_mon_on = false;
      mon_emit_hello();
    }
    else if (argc == 2 && strcmp(argv[1], "status") == 0) mon_emit_hello();
    else vcp("?? usage: mon <on|off|status>\r\n");
  }
  else if (strcmp(c, "fwcrc") == 0)
  {
    /* The CRC-32 (zlib's) of the flash the firmware runs from, over the
     * length of a .bin the PC holds, so the bring-up tool can tell whether
     * that build is already on the board without the ROM bootloader. */
    char* end = NULL;
    unsigned long n = (argc == 2) ? strtoul(argv[1], &end, 0) : 0ul;
    if (argc != 2 || end == argv[1] || *end != '\0' || n == 0ul || n > DEV_APP_FW_MAX_BYTES)
      vcp("?? usage: fwcrc <bytes> (1..%lu)\r\n", (unsigned long)DEV_APP_FW_MAX_BYTES);
    else
      vcp("#FWCRC len=%lu crc=%08lx\r\n", n,
          (unsigned long)prof_store_crc32(0u, (const uint8_t*)FLASH_BASE, (size_t)n));
  }
  else vcp("?? unknown command '%s' (try help)\r\n", c);
}

/* ======================================================================== */
/* REPL plumbing                                                             */
/* ======================================================================== */

void dev_repl_rx_event(uint16_t size)
{
  s_repl_rx_head = (uint16_t)(size % REPL_RX_RING_LEN);
}

void dev_repl_rx_error(void)
{
  s_repl_rx_head = 0;
  s_repl_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_repl_rx, REPL_RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
}

void dev_repl_init(void)
{
  s_repl_rx_head = s_repl_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_repl_rx, REPL_RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);

  vcp("\r\n=========================================================\r\n");
  vcp(" APEX reference device  (" DEV_APP_BOARD_NAME ")\r\n");
  vcp(" sysclk=%u Hz  adc=%s  APEX=USART1 115200  REPL=this VCP\r\n",
      (unsigned)HAL_RCC_GetSysClockFreq(), adc_ready() ? "ok" : "off");
  vcp(" Type 'help' for commands.\r\n");
  vcp("=========================================================\r\n");
  vcp("apex> ");
}

static void drain_repl_rx(void)
{
  uint16_t head = s_repl_rx_head;
  while (s_repl_rx_tail != head)
  {
    uint8_t c = s_repl_rx[s_repl_rx_tail];
    s_repl_rx_tail = (uint16_t)((s_repl_rx_tail + 1u) % REPL_RX_RING_LEN);

    if (c == '\r' || c == '\n')
    {
      vcp_bytes("\r\n", 2);
      s_line[s_line_len] = '\0';
      /* Clear the editor before dispatch: a command whose effect logs through
       * the async bracket would otherwise redraw the line onto its response. */
      uint16_t had = s_line_len;
      s_line_len = 0;
      if (had > 0) dispatch_line(s_line);
      vcp_bytes("apex> ", 6);
    }
    else if (c == 0x08 || c == 0x7f)
    {
      if (s_line_len > 0)
      {
        s_line_len--;
        vcp_bytes("\b \b", 3);
      }
    }
    else if (c >= 0x20 && c < 0x7f)
    {
      if (s_line_len < REPL_LINE_MAX - 1u)
      {
        s_line[s_line_len++] = (char)c;
        vcp_bytes((const char*)&c, 1);
      }
    }
  }
}

void dev_repl_tick(uint32_t now_ms)
{
  drain_repl_rx();
  mon_tick(now_ms);
  if (s_diag_on && (uint32_t)(now_ms - s_diag_ms) >= 1000u)
  {
    s_diag_ms = now_ms;
    async_begin();
    print_diag();
    async_end();
  }
}
