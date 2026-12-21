/*
 * host_repl.c — the REPL: line editor over the ST-Link VCP (USART2), command
 * dispatch, and the `status` / `diag` / `osd` reporting.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

#include <string.h>

#include "dac.h" /* APEX_AOUT_PIN_NAME */
#include "main.h"
#include "usart.h"

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_host.h"

/* ======================================================================== */
/* Token / number parsing                                                    */
/* ======================================================================== */

static bool parse_u32(const char* s, uint32_t* out)
{
  if (!s || !*s) return false;
  uint32_t v = 0;
  for (const char* p = s; *p; p++)
  {
    if (*p < '0' || *p > '9') return false;
    v = v * 10u + (uint32_t)(*p - '0');
  }
  *out = v;
  return true;
}

/* Up to two hex digits, optional 0x prefix (for `mon mask`). */
static bool parse_hex8(const char* s, uint8_t* out)
{
  if (!s || !*s) return false;
  if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s += 2;
  if (!*s) return false;
  uint32_t v = 0;
  uint8_t n = 0; /* hex digits consumed, at most 2 */
  for (const char* p = s; *p; p++, n++)
  {
    uint8_t d;
    if (*p >= '0' && *p <= '9') d = (uint8_t)(*p - '0');
    else if (*p >= 'a' && *p <= 'f') d = (uint8_t)(*p - 'a' + 10);
    else if (*p >= 'A' && *p <= 'F') d = (uint8_t)(*p - 'A' + 10);
    else return false;
    if (n >= 2) return false;
    v = (v << 4) | d;
  }
  *out = (uint8_t)v;
  return true;
}

#define MAX_ARGS 6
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

/* ======================================================================== */
/* Reporting                                                                 */
/* ======================================================================== */

static void print_help(void)
{
  vcp("commands:\r\n"
      "  help                       this list\r\n"
      "  status                     host model + discovered devices\r\n");
  vcp("  stage <standby|gnd|throttle|flying>   set logical flight stage\r\n"
      "  arm | disarm               toggle FC armed\r\n");
  vcp("  throttle <pct>             set throttle 0..100\r\n"
      "  power <W>                  set motor power draw (current-sense line)\r\n");
  vcp("  flight <unknown|standby|gnd|flying|fault>   raw HOST_STATE\r\n"
      "  gpio <3|4> <0|1>           manually drive a connector line\r\n");
  vcp("  aout <mV> | aout raw <code> | aout auto   motor-current line\r\n"
      "                             (" APEX_AOUT_PIN_NAME ", 0.3V+0.5mV/W; 'dac' alias)\r\n");
  vcp("  start <dev> <idx>          send START_PRECONDITION\r\n"
      "  enable <dev> | disable <dev> | trigger <dev>\r\n");
  vcp("  display <dev> [chars] [banners]   send HOST_DISPLAY_INFO (OSD real estate)\r\n"
      "  phys <dev>                 request PHYS_INFO (mass + inertia)\r\n"
      "  name <dev> [bytes]         request NAME_REPLY\r\n");
  vcp("  airframe <on|off>          airframe host profile (ifaces, PHYS phase,\r\n"
      "                             display 10/1, one-shot auto-start, pin rule)\r\n");
  vcp("  hb <on|off>                host heartbeat (HOST_STATE broadcast)\r\n"
      "  warn <hex>                 HOST_STATE warnings bitfield (01=RC_LINK_LOSS)\r\n"
      "  rstreq [dev|all]           send RESET_REQUEST (re-enumerate)\r\n");
  vcp("  osd [dev]                  show latest OSD strings (DISPLAY_TEXT)\r\n"
      "  diag [on|off]              link diag: snapshot, or toggle 2 s auto\r\n");
  vcp("  mon <on|off|status>        machine-readable frame/state monitor\r\n"
      "  mon mask <hex>             traffic_type bitmask for #RX/#TX (ff=all)\r\n");
  vcp("  auto <on|off>              autonomous host-condition firing\r\n");
  vcp("  retx <on|off>              re-send a COMMAND whose ACK is lost (300 ms, 3 attempts)\r\n");
  vcp("  run [dev]                  hands-free full-stage walk\r\n"
      "  reset                      back to STANDBY / disarmed\r\n");
}

/* Link-diagnostic snapshot (raw APEX RX, framer stats, host slots, RX tap). No
 * async bracketing here — the periodic caller in the tick wraps it; the `diag`
 * command runs synchronously and lets dispatch print the trailing prompt. */
void print_diag(uint32_t now_ms)
{
  uint8_t n = 0;
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
    if (s_devs[i].in_use) n++;
  vcp("[diag] apex_rx=%lu devs=%u core=%u | u1.RxState=0x%lx dma_ndtr=%lu/%u\r\n",
      (unsigned long)g_apex_rx_total, n,
      (unsigned)apex_host_device_count(&s_host),
      (unsigned long)huart1.RxState,
      (unsigned long)__HAL_DMA_GET_COUNTER(&hdma_usart1_rx),
      (unsigned)APEX_RX_RING_LEN);
  vcp("[diag] framer: ok=%lu cobs=%lu crc=%lu ver=%lu len=%lu\r\n",
      (unsigned long)s_host.framer.frames_ok,
      (unsigned long)s_host.framer.frames_dropped_cobs,
      (unsigned long)s_host.framer.frames_dropped_crc,
      (unsigned long)s_host.framer.frames_dropped_version,
      (unsigned long)s_host.framer.frames_dropped_length);
  vcp("[diag] slots:");
  for (int si = 0; si < APEX_HOST_MAX_DEVICES; si++)
  {
    const apex_host_device_slot_t* sl = &s_host.devices[si];
    if (sl->device_id != APEX_DEVICE_ID_UNASSIGNED)
      vcp(" [id=%u %s rx_age=%lums]", sl->device_id,
          dev_status_name(sl->status),
          (unsigned long)(now_ms - sl->last_rx_ms));
  }
  vcp("\r\n");
  vcp("[diag] rx_raw[%u]:", g_rxtap_len);
  for (uint8_t i = 0; i < g_rxtap_len; i++) vcp(" %02x", g_rxtap[i]);
  vcp("\r\n");
}

/* Snapshot the latest OSD strings a device has pushed via DISPLAY_TEXT. */
static void print_osd(uint8_t device_id)
{
  tracked_dev_t* d = dev_lookup(device_id);
  if (!d || !d->in_use)
  {
    vcp("osd: dev %u not tracked\r\n", device_id);
    return;
  }
  vcp("osd dev %u:\r\n", device_id);
  bool any = false;
  for (uint8_t i = 0; i < APEX_ACT_DISPLAY_N_PRECOND_TARGETS; i++)
  {
    if (d->osd[i][0])
    {
      vcp("  precond %u (0x%02x): \"%s\"\r\n", i, i, d->osd[i]);
      any = true;
    }
  }
  for (uint8_t i = 0; i < APEX_ACT_DISPLAY_N_BANNER_TARGETS; i++)
  {
    uint8_t slot = (uint8_t)(APEX_ACT_DISPLAY_N_PRECOND_TARGETS + i);
    if (d->osd[slot][0])
    {
      vcp("  banner %u (0x%02x): \"%s\"\r\n", i,
          (unsigned)(APEX_ACT_DISPLAY_TARGET_BANNER_MIN + i), d->osd[slot]);
      any = true;
    }
  }
  if (!any) vcp("  (no OSD text received yet)\r\n");
}

static void print_status(void)
{
  uint16_t mv = s_aout_manual ? aout_count_to_mv(s_aout_manual_count)
                              : aout_model_mv();

  vcp("host: armed=%u throttle=%u%% flight=%s auto=%s\r\n",
      s_armed,
      s_throttle_pct,
      flight_state_name(s_flight_state),
      s_auto ? "on" : "off");
  vcp("profile: airframe=%s hb=%s warn=0x%02x ifaces=0x%02x provisional=%u retx=%s\r\n",
      s_airframe ? "on" : "off", s_hb ? "on" : "off", s_warn,
      s_host.cfg.supported_interfaces, s_host.cfg.run_phys_provisional ? 1u : 0u,
      s_retx ? "on" : "off");
  vcp("power: %u W (takeoff >= %u W -> %s)\r\n",
      s_power_w, TAKEOFF_POWER_W,
      (s_power_w >= TAKEOFF_POWER_W) ? "ABOVE" : "below");
  vcp("aout: %s %umV (" APEX_AOUT_PIN_NAME ", sense model 0.3V + 0.5mV/W)  gpio: Pin3=%s Pin4=%s\r\n",
      s_aout_manual ? "manual" : "auto",
      mv,
      s_gpio_manual[0] ? (s_gpio_manual_level[0] ? "1*" : "0*") : "auto",
      s_gpio_manual[1] ? (s_gpio_manual_level[1] ? "1*" : "0*") : "auto");

  bool any = false;
  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    tracked_dev_t* d = &s_devs[i];
    if (!d->in_use) continue;
    any = true;
    vcp("dev %u: state=%s remaining=%u preconds=%u\r\n",
        d->device_id,
        act_state_name(d->state),
        d->activations_remaining,
        d->n_precond);
    for (uint8_t j = 0; j < d->n_precond; j++)
    {
      vcp("       p%u=%s\r\n", j, precond_state_name(d->precond_states[j]));
    }
  }
  if (!any) vcp("dev:  (none discovered yet)\r\n");
}

/* ======================================================================== */
/* Command dispatch                                                          */
/* ======================================================================== */

static void dispatch_line(char* line)
{
  char* argv[MAX_ARGS];
  int argc = tokenize(line, argv, MAX_ARGS);
  if (argc == 0)
  {
    vcp("apex> ");
    return;
  }

  const char* cmd = argv[0];
  uint32_t a = 0, b = 0;

  if (strcmp(cmd, "help") == 0)
  {
    print_help();
  }
  else if (strcmp(cmd, "status") == 0)
  {
    print_status();
  }
  else if (strcmp(cmd, "stage") == 0 && argc >= 2)
  {
    apply_stage(argv[1]);
  }
  else if (strcmp(cmd, "arm") == 0)
  {
    s_armed = true;
    vcp("armed\r\n");
  }
  else if (strcmp(cmd, "disarm") == 0)
  {
    s_armed = false;
    vcp("disarmed\r\n");
  }
  else if (strcmp(cmd, "throttle") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    s_throttle_pct = (a > 100u) ? 100u : (uint8_t)a;
    vcp("throttle=%u%%\r\n", s_throttle_pct);
  }
  else if (strcmp(cmd, "power") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    s_power_w = (a > 60000u) ? 60000u : (uint16_t)a;
    vcp("power=%u W -> current-sense %umV (takeoff >= %u W: %s)\r\n",
        s_power_w, aout_model_mv(), TAKEOFF_POWER_W,
        (s_power_w >= TAKEOFF_POWER_W) ? "ABOVE" : "below");
  }
  else if (strcmp(cmd, "flight") == 0 && argc >= 2)
  {
    bool ok = true;
    if (strcmp(argv[1], "unknown") == 0)
      s_flight_state = APEX_FLIGHT_STATE_UNKNOWN;
    else if (strcmp(argv[1], "standby") == 0)
      s_flight_state = APEX_FLIGHT_STATE_STANDBY;
    else if (strcmp(argv[1], "gnd") == 0)
      s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_GND;
    else if (strcmp(argv[1], "flying") == 0)
      s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_FLYING;
    else if (strcmp(argv[1], "fault") == 0)
      s_flight_state = APEX_FLIGHT_STATE_FAULT;
    else
    {
      vcp("bad flight state\r\n");
      ok = false;
    }
    if (ok)
    {
      push_host_state();
      vcp("flight=%s\r\n", flight_state_name(s_flight_state));
    }
  }
  else if (strcmp(cmd, "gpio") == 0 && argc >= 3 && parse_u32(argv[1], &a) &&
           parse_u32(argv[2], &b))
  {
    int k = (a == 3) ? 0 : (a == 4) ? 1 : -1;
    if (k < 0)
    {
      vcp("pin must be 3 or 4\r\n");
    }
    else
    {
      s_gpio_manual[k] = true;
      s_gpio_manual_level[k] = (b != 0);
      drive_conn_pin((uint8_t)a, s_gpio_manual_level[k]);
      vcp("gpio Pin%u=%u (manual)\r\n", (unsigned)a, s_gpio_manual_level[k]);
    }
  }
  else if ((strcmp(cmd, "aout") == 0 || strcmp(cmd, "dac") == 0) && argc >= 2)
  {
    if (strcmp(argv[1], "auto") == 0)
    {
      s_aout_manual = false;
      vcp("aout auto (current-sense model, power-linked)\r\n");
    }
    else if (strcmp(argv[1], "raw") == 0 && argc >= 3 && parse_u32(argv[2], &a))
    {
      s_aout_manual = true;
      s_aout_manual_count =
          (a > AOUT_FULL_COUNT) ? AOUT_FULL_COUNT : (uint16_t)a;
      vcp("aout raw code=%u/%u (%umV)\r\n",
          s_aout_manual_count,
          (unsigned)AOUT_FULL_COUNT,
          aout_count_to_mv(s_aout_manual_count));
    }
    else if (parse_u32(argv[1], &a))
    {
      uint32_t mv = (a > AOUT_VREF_MV) ? AOUT_VREF_MV : a;
      s_aout_manual = true;
      s_aout_manual_count = (uint16_t)(mv * AOUT_FULL_COUNT / AOUT_VREF_MV);
      vcp("aout=%lumV (code %u/%u)\r\n",
          (unsigned long)mv,
          s_aout_manual_count,
          (unsigned)AOUT_FULL_COUNT);
    }
    else
    {
      vcp("usage: aout <mV> | aout raw <code> | aout auto | aout scale "
          "<mV>\r\n");
    }
  }
  else if (strcmp(cmd, "start") == 0 && argc >= 3 && parse_u32(argv[1], &a) &&
           parse_u32(argv[2], &b))
  {
    vcp("START_PRECONDITION dev %lu precond %lu\r\n",
        (unsigned long)a,
        (unsigned long)b);
    host_cmd_send((uint8_t)a, APEX_ACT_CMD_START_PRECONDITION, (uint8_t)b);
  }
  else if (strcmp(cmd, "enable") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("SET_ENABLED dev %lu\r\n", (unsigned long)a);
    host_cmd_send((uint8_t)a, APEX_ACT_CMD_SET_ENABLED, 0);
  }
  else if (strcmp(cmd, "disable") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("SET_DISABLED dev %lu\r\n", (unsigned long)a);
    host_cmd_send((uint8_t)a, APEX_ACT_CMD_SET_DISABLED, 0);
  }
  else if (strcmp(cmd, "trigger") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("TRIGGER dev %lu\r\n", (unsigned long)a);
    host_cmd_send((uint8_t)a, APEX_ACT_CMD_TRIGGER, 0);
  }
  else if (strcmp(cmd, "display") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    uint32_t chars   = s_airframe ? HOST_APP_DISPLAY_CHARS_AIRFRAME : HOST_APP_DISPLAY_CHARS;
    uint32_t banners = s_airframe ? HOST_APP_DISPLAY_BANNERS_AIRFRAME : HOST_APP_DISPLAY_BANNERS;
    if (argc >= 3 && !parse_u32(argv[2], &chars)) chars = 0xFFFFu;
    if (argc >= 4 && !parse_u32(argv[3], &banners)) banners = 0xFFFFu;
    if (chars > 255u || banners > 255u)
    {
      vcp("usage: display <dev> [chars 0..255] [banners 0..255]\r\n");
    }
    else
    {
      vcp("HOST_DISPLAY_INFO dev %lu (char_limit=%lu banners=%lu)\r\n",
          (unsigned long)a, (unsigned long)chars, (unsigned long)banners);
      apex_activation_host_send_display_info(&s_acthost, (uint8_t)a,
                                             (uint8_t)chars, (uint8_t)banners);
    }
  }
  else if (strcmp(cmd, "phys") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    vcp("PHYS_REQUEST dev %lu\r\n", (unsigned long)a);
    apex_host_request_phys(&s_host, (uint8_t)a);
  }
  else if (strcmp(cmd, "name") == 0 && argc >= 2 && parse_u32(argv[1], &a))
  {
    uint32_t bytes = 32u;
    if (argc >= 3 && (!parse_u32(argv[2], &bytes) || bytes > 255u))
    {
      vcp("usage: name <dev> [bytes 0..255]\r\n");
    }
    else
    {
      vcp("NAME_REQUEST dev %lu (bytes_allocated=%lu)\r\n",
          (unsigned long)a, (unsigned long)bytes);
      apex_host_request_name(&s_host, (uint8_t)a, (uint8_t)bytes);
    }
  }
  else if (strcmp(cmd, "airframe") == 0 && argc >= 2)
  {
    if (strcmp(argv[1], "on") != 0 && strcmp(argv[1], "off") != 0)
    {
      vcp("usage: airframe <on|off>\r\n");
    }
    else
    {
      apply_airframe(strcmp(argv[1], "on") == 0);
      vcp("airframe host profile %s (ifaces=0x%02x provisional=%u display=%u/%u)\r\n",
          s_airframe ? "on" : "off", s_host.cfg.supported_interfaces,
          s_host.cfg.run_phys_provisional ? 1u : 0u,
          s_airframe ? HOST_APP_DISPLAY_CHARS_AIRFRAME : HOST_APP_DISPLAY_CHARS,
          s_airframe ? HOST_APP_DISPLAY_BANNERS_AIRFRAME : HOST_APP_DISPLAY_BANNERS);
    }
  }
  else if (strcmp(cmd, "hb") == 0 && argc >= 2)
  {
    if (strcmp(argv[1], "on") != 0 && strcmp(argv[1], "off") != 0)
    {
      vcp("usage: hb <on|off>\r\n");
    }
    else
    {
      apply_hb(strcmp(argv[1], "on") == 0);
      vcp("host heartbeat %s (HOST_STATE period %lu ms)\r\n",
          s_hb ? "on" : "off", (unsigned long)s_host.cfg.host_state_period_ms);
    }
  }
  else if (strcmp(cmd, "warn") == 0 && argc >= 2)
  {
    uint8_t w;
    if (!parse_hex8(argv[1], &w))
    {
      vcp("usage: warn <hex> (00=none, 01=RC_LINK_LOSS)\r\n");
    }
    else
    {
      apply_warn(w);
      vcp("warnings=0x%02x\r\n", w);
    }
  }
  else if (strcmp(cmd, "rstreq") == 0)
  {
    uint8_t id = APEX_DEVICE_ID_BROADCAST;
    bool ok = true;
    if (argc >= 2 && strcmp(argv[1], "all") != 0)
    {
      if (!parse_u32(argv[1], &a) || a == 0u || a > 0xFFu)
      {
        vcp("usage: rstreq [dev|all]\r\n");
        ok = false;
      }
      else
      {
        id = (uint8_t)a;
      }
    }
    if (ok)
    {
      apex_status_t st = apex_host_request_reenumeration(&s_host, id);
      if (id == APEX_DEVICE_ID_BROADCAST)
        vcp("RESET_REQUEST broadcast (%d)\r\n", (int)st);
      else
        vcp("RESET_REQUEST dev %u (%d)\r\n", id, (int)st);
    }
  }
  else if (strcmp(cmd, "osd") == 0)
  {
    if (argc >= 2 && parse_u32(argv[1], &a))
    {
      print_osd((uint8_t)a);
    }
    else
    {
      bool any = false;
      for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
        if (s_devs[i].in_use) { print_osd(s_devs[i].device_id); any = true; }
      if (!any) vcp("osd: no devices tracked\r\n");
    }
  }
  else if (strcmp(cmd, "mon") == 0)
  {
    if (argc >= 2 && strcmp(argv[1], "on") == 0)
    {
      s_mon_on = true;
      /* s_mon_rx_synced is maintained by drain_apex_rx while the monitor is
       * off: mid-frame -> discard to the next delimiter; on a frame boundary
       * -> the next frame is reported whole. */
      mon_rx_reset();
      mon_snapshot(&s_mon_last); /* seed so the tick doesn't re-emit at once */
      vcp("mon on (records: #RX #TX #ST #MON #DROP)\r\n");
      mon_emit_hello(true);
      mon_emit_state(&s_mon_last);
    }
    else if (argc >= 2 && strcmp(argv[1], "off") == 0)
    {
      s_mon_on = false;
      mon_rx_reset();
      vcp("mon off\r\n");
      mon_emit_hello(false); /* still emitted so the PC sees the ack */
    }
    else if (argc >= 3 && strcmp(argv[1], "mask") == 0)
    {
      uint8_t m;
      if (parse_hex8(argv[2], &m))
      {
        s_mon_tt_mask = m;
        vcp("mon mask=0x%02x (bit n passes traffic_type n; bit 0 = other)\r\n", m);
        mon_emit_hello(s_mon_on);
      }
      else
      {
        vcp("usage: mon mask <hex> (e.g. ff=all, f7=hide ANALOG_HMI, 06=CONFIG+ACTIVATION)\r\n");
      }
    }
    else
    {
      vcp("mon %s mask=0x%02x rx_ovf=%lu masked=%lu\r\n",
          s_mon_on ? "on" : "off", s_mon_tt_mask,
          (unsigned long)s_mon_rx_drops, (unsigned long)s_mon_masked);
      mon_emit_hello(s_mon_on);
    }
  }
  else if (strcmp(cmd, "diag") == 0)
  {
    if (argc >= 2 && strcmp(argv[1], "on") == 0)
    {
      s_diag_on = true;
      vcp("diag periodic on (2 s)\r\n");
    }
    else if (argc >= 2 && strcmp(argv[1], "off") == 0)
    {
      s_diag_on = false;
      vcp("diag periodic off\r\n");
    }
    else
    {
      print_diag(HAL_GetTick()); /* one-shot snapshot */
    }
  }
  else if (strcmp(cmd, "retx") == 0 && argc >= 2)
  {
    s_retx = (strcmp(argv[1], "on") == 0);
    vcp("COMMAND retransmit %s\r\n", s_retx ? "on" : "off");
  }
  else if (strcmp(cmd, "auto") == 0 && argc >= 2)
  {
    s_auto = (strcmp(argv[1], "on") == 0);
    vcp("auto firing %s\r\n", s_auto ? "on" : "off");
  }
  else if (strcmp(cmd, "run") == 0)
  {
    s_run_dev = (argc >= 2 && parse_u32(argv[1], &a)) ? (uint8_t)a : 0;
    s_run_step = RUN_WAIT_DISCOVERY;
    s_run_step_ms = HAL_GetTick();
    if (s_run_step_ms == 0) s_run_step_ms = 1;
    vcp("run started (target dev %s); waiting for discovery...\r\n",
        s_run_dev ? "set" : "first");
    /* run_tick's own output is bracketed (repl_async_*), so fall through to a
     * normal prompt rather than leaving the line bare until discovery. */
  }
  else if (strcmp(cmd, "loopback") == 0)
  {
    /* USART1 self-test. Jumper THIS board's PC4<->PC5, then run `loopback`.
     * Transmit a known pattern out USART1_TX and watch the RX DMA counter.
     *   NDTR moves  -> this board's USART1 TX+RX+pins are all good, so the
     *                  fault is the cross-board wire or the OTHER board's pin.
     *   NDTR frozen -> this board's own USART1 pin path is dead (solder
     *                  bridge / wrong pin / AF not reaching the pad). */
    static const uint8_t pat[16] = {
      'A','P','E','X','L','O','O','P','B','A','C','K','\r','\n',0xAA,0x55};
    uint32_t ndtr_before = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    HAL_UART_Transmit(&huart1, (uint8_t *)pat, sizeof pat, 50);
    HAL_Delay(5);
    uint32_t ndtr_after = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    uint32_t got = (ndtr_before >= ndtr_after)
                       ? (ndtr_before - ndtr_after)
                       : (ndtr_before + APEX_RX_RING_LEN - ndtr_after);
    vcp("loopback: sent %u, rx-dma captured %lu (ndtr %lu->%lu) -> USART1 %s\r\n",
        (unsigned)sizeof pat, (unsigned long)got,
        (unsigned long)ndtr_before, (unsigned long)ndtr_after,
        got ? "PINS OK (fault is the wire or the other board)"
            : "DEAD on THIS board (solder bridge / pin)");
  }
  else if (strcmp(cmd, "reset") == 0)
  {
    s_aout_manual = false;
    s_auto = true;
    s_run_step = RUN_IDLE;
    apply_hb(true);   /* the airframe profile survives reset */
    if (s_warn) apply_warn(0);
    apply_stage("standby");
  }
  else
  {
    vcp("unknown/!args: '%s' (try 'help')\r\n", cmd);
  }

  vcp("apex> ");
}

void drain_repl_rx(void)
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
      /* Clear the editor before dispatch: a command that transmits synchronously
       * fires the async bracket, which would redraw the line onto the response. */
      uint16_t had = s_line_len;
      s_line_len = 0;
      if (had > 0)
      {
        dispatch_line(s_line);
      }
      else
      {
        vcp("apex> ");
      }
    }
    else if (c == 0x08 || c == 0x7f)
    { /* backspace / DEL */
      if (s_line_len > 0)
      {
        s_line_len--;
        vcp_bytes("\b \b", 3);
      }
    }
    else if (c >= 0x20 && c < 0x7f)
    { /* printable */
      if (s_line_len < REPL_LINE_MAX - 1u)
      {
        s_line[s_line_len++] = (char)c;
        vcp_bytes((const char*)&c, 1); /* echo */
      }
    }
    /* other control bytes ignored */
  }
}
