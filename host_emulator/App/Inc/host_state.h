/*
 * host_state.h — internal shared surface for the APEX host emulator.
 *
 * The emulator app is split into focused translation units (host_vcp,
 * host_monitor, host_transport, host_devtable, host_activation, host_flight,
 * host_repl) that all share one host model. This header is their common
 * contract: the tunables, the shared types, the `extern` host-model state
 * (defined once in host_state.c), and the inter-module function prototypes.
 *
 * It is internal to the App/ layer; the public entry points stay in
 * apex_host_app.h. Not for use outside host_emulator/App.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef HOST_STATE_H
#define HOST_STATE_H

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_host.h"

/* ======================================================================== */
/* Tunables                                                                  */
/* ======================================================================== */

/* RX rings. Four max-encoded frames: a monitor-mode hex record can stall the
 * cooperative loop ~50 ms, about two frames at line rate. */
#define APEX_RX_RING_LEN (4u * APEX_MAX_ENCODED_FRAME_LENGTH)
#define REPL_RX_RING_LEN 128u
#define REPL_LINE_MAX    96u

/* Board identity for the banner and the #MON handshake (-DSTM32G491xx /
 * -DSTM32H533xx come from //platforms). */
#if defined(STM32G491xx)
#define HOST_APP_BOARD_NAME "NUCLEO-G491RE"
#define HOST_APP_BOARD_TAG  "G491"
#elif defined(STM32H533xx)
#define HOST_APP_BOARD_NAME "NUCLEO-H533RE"
#define HOST_APP_BOARD_TAG  "H533"
#else
#define HOST_APP_BOARD_NAME "NUCLEO-G071RB"
#define HOST_APP_BOARD_TAG  "G071"
#endif

/* How many activation devices we keep full state for at once. Conformance runs
 * are typically one device; four is comfortable headroom without burning RAM.
 */
#define HOST_APP_MAX_TRACKED 4u

/* Motor-current analog line: the board's DAC (APEX_AOUT_DAC_CHANNEL in dac.h:
 * PA4 on the G0/G4, PA5/D13 on the H533), 12-bit. Reference is the 3.3 V
 * rail; the DAC code runs 0..4095 for 0..3.3 V. */
#define AOUT_VREF_MV    3300u
#define AOUT_FULL_COUNT 4095u

/* Motor-current-sense model. The line emulates a current-sense resistor + offset
 * amplifier: V = 0.3 V offset + 0.1 V per 200 W drawn (= 300 mV + 0.5 mV/W). So
 * the ~400 W takeoff threshold lands at ~500 mV. In `auto` mode the DAC tracks
 * the emulated power draw `s_power_w`; the flight stages set representative
 * power levels (and `power <W>` sets it directly). */
#define AOUT_OFFSET_MV    300u
#define AOUT_MV_PER_W_NUM 1u /* 0.5 mV/W = 1/2 */
#define AOUT_MV_PER_W_DEN 2u
#define TAKEOFF_POWER_W   400u
#define POWER_STANDBY_W   0u
#define POWER_GND_W       50u   /* armed, props at idle */
#define POWER_THROTTLE_W  250u  /* spooled up, below takeoff */
#define POWER_FLYING_W    500u  /* airborne, above the 400 W takeoff threshold */

/* Default throttle applied by the "throttle"/"flying" stages and `run`. */
#define HOST_APP_DEFAULT_THROTTLE 60u

/* `run` step dwell time. Generous so preconditions validate and STATUS (≥1 Hz)
 * refreshes between steps. */
#define RUN_STEP_MS 2500u
/* How long `run` waits for the device to reach READY / ENABLED before moving
 * on. */
#define RUN_WAIT_MS 6000u

#define HOST_APP_IFACES_ALL                                          \
  (APEX_INTERFACE_FLAG_I2C | APEX_INTERFACE_FLAG_GPIO |               \
   APEX_INTERFACE_FLAG_USB | APEX_INTERFACE_FLAG_CVBS)
/* Interfaces the airframe host grants. */
#define HOST_APP_IFACES_AIRFRAME                                        \
  (APEX_INTERFACE_FLAG_I2C | APEX_INTERFACE_FLAG_GPIO | APEX_INTERFACE_FLAG_CVBS)
/* HOST_DISPLAY_INFO char_limit / banner lines: airframe host, then default. */
#define HOST_APP_DISPLAY_CHARS_AIRFRAME   10u
#define HOST_APP_DISPLAY_BANNERS_AIRFRAME 1u
#define HOST_APP_DISPLAY_CHARS         32u
#define HOST_APP_DISPLAY_BANNERS       2u
#define HOST_APP_HOST_STATE_MS         1000u

/* RX rings are plain SRAM buffers — the Cortex-M0+ has no data cache, so UART
 * DMA and the CPU are inherently coherent; no placement tricks are needed. */
#define DMA_BUF __attribute__((aligned(4)))

/* ======================================================================== */
/* Shared types                                                              */
/* ======================================================================== */

/* Host-model snapshot compared each tick to detect changes worth a #ST. */
typedef struct
{
  uint8_t armed;
  uint8_t thr;
  uint8_t flight;
  uint8_t auto_on;
  uint8_t aout_manual;
  uint8_t gpio3; /* 0/1 = manual level, 2 = auto */
  uint8_t gpio4;
  uint8_t run;
  uint8_t airframe;
  uint8_t hb;
  uint8_t warn;
  uint16_t power;
  uint16_t mv;
} mon_state_t;

/* Per-device activation state. */
typedef struct
{
  bool in_use;
  uint8_t device_id;
  bool has_cap;
  /* A STATUS has arrived this session, so precond_states[] is real (§7.4). */
  bool has_status;
  apex_activation_capability_t cap;
  apex_activation_state_t state;
  uint8_t n_precond;
  uint8_t precond_states[APEX_ACTIVATION_MAX_PRECONDITIONS];
  uint8_t activations_remaining;
  /* Bit i set once we've sent START_PRECONDITION for precond i while its
   * host-condition held; cleared when the condition drops, so a re-armed
   * condition re-fires. */
  uint16_t start_sent_mask;
  /* Latest OSD text pushed by the device via advisory DISPLAY_TEXT (§6.8),
   * indexed by display-target slot: 0..15 = precondition lines (targets
   * 0x00..0x0F), 16..30 = banner lines (0xF0..0xFE). Empty string = unset or
   * cleared. Surfaced on demand by the `osd` command. */
  char osd[APEX_ACT_DISPLAY_N_TARGETS][APEX_ACT_DISPLAY_CHAR_LIMIT_DEFAULT + 1u];
} tracked_dev_t;

/* `run` sequencer. */
typedef enum
{
  RUN_IDLE = 0,
  RUN_WAIT_DISCOVERY,
  RUN_STANDBY,
  RUN_GND,
  RUN_THROTTLE,
  RUN_FLYING,
  RUN_WAIT_READY,
  RUN_WAIT_ENABLED,
  RUN_DONE,
} run_step_t;

/* ======================================================================== */
/* Shared state (defined in host_state.c)                                    */
/* ======================================================================== */

extern apex_host_t s_host;
extern apex_activation_host_t s_acthost;

/* APEX RX ring (USART1). */
extern DMA_BUF uint8_t s_apex_rx[APEX_RX_RING_LEN];
extern volatile uint16_t s_apex_rx_head; /* ISR (HAL RxEvent) */
extern volatile uint32_t s_apex_rx_recv; /* ISR: cumulative bytes DMA has written (lap-accurate) */
extern uint16_t s_apex_rx_tail;          /* main loop */
extern uint32_t g_apex_rx_total;         /* diag: total APEX bytes drained */
extern volatile bool s_apex_rx_reset_pending; /* error ISR -> drain: discard ring + resync */
extern uint8_t  g_rxtap[32];             /* diag: most-recent raw APEX RX bytes */
extern uint8_t  g_rxtap_len;             /* diag: valid bytes in g_rxtap */

/* Monitor mode (`mon on`) state; see host_monitor.c. */
extern bool     s_mon_on;
extern uint8_t  s_mon_tt_mask; /* bit n passes traffic_type n (1..7); bit 0 = other */
extern uint8_t  s_mon_rx_buf[APEX_MAX_ENCODED_FRAME_LENGTH]; /* one encoded RX frame */
extern uint16_t s_mon_rx_len;
extern bool     s_mon_rx_ovf;          /* current frame overran s_mon_rx_buf */
extern uint32_t s_mon_rx_drops;        /* monitor frames over the encoded max, counted not emitted */
extern uint32_t s_mon_masked;          /* frames suppressed by s_mon_tt_mask (cumulative) */
extern uint32_t s_mon_ring_ovf;        /* APEX RX ring laps: unread bytes overwritten (data loss) */
extern uint32_t s_mon_bp;              /* monitor backpressure skips: hex emit dropped to catch up */
extern bool     s_mon_rx_synced;       /* raw RX stream is on a frame boundary (tracked with the monitor off too) */
extern uint32_t s_mon_reported_drops;  /* values at the last #DROP record */
extern uint32_t s_mon_reported_masked;
extern uint32_t s_mon_reported_ring_ovf;
extern uint32_t s_mon_reported_bp;
extern uint32_t s_mon_drop_ms;         /* #DROP rate limit anchor */
extern mon_state_t s_mon_last;

/* REPL RX ring (USART2, ST-Link VCP). */
extern DMA_BUF uint8_t s_repl_rx[REPL_RX_RING_LEN];
extern volatile uint16_t s_repl_rx_head;
extern uint16_t s_repl_rx_tail;
extern char s_line[REPL_LINE_MAX];
extern uint16_t s_line_len;

/* Emulated host model. */
extern bool s_armed;
extern uint8_t s_throttle_pct; /* 0..100 */
extern apex_flight_state_t s_flight_state;
extern bool s_auto;     /* autonomous host-condition firing */
extern bool s_diag_on;  /* periodic [diag] auto-print; off by default (`diag on`) */

/* airframe host profile (`airframe on`): the production airframe host's
 * interface set, provisional PHYS phase, display limits, auto-start and pin
 * rules. */
extern bool s_airframe;
/* Host heartbeat (`hb on|off`): the periodic HOST_STATE broadcast. */
extern bool s_hb;
/* HOST_STATE warnings bitfield (`warn <hex>`). */
extern uint8_t s_warn;

/* Analog motor-current line (board DAC; see dac.h). */
extern bool s_aout_manual;           /* true: held at s_aout_manual_count */
extern uint16_t s_aout_manual_count; /* DAC code 0..AOUT_FULL_COUNT */
extern uint16_t s_power_w; /* emulated power draw (W); drives the auto current-sense line */

/* Manual GPIO override per connector pin (index 0 = Pin 3, 1 = Pin 4). */
extern bool s_gpio_manual[2];
extern bool s_gpio_manual_level[2];

extern tracked_dev_t s_devs[HOST_APP_MAX_TRACKED];

/* `run` sequencer. */
extern run_step_t s_run_step;
extern uint32_t s_run_step_ms;
extern uint8_t s_run_dev; /* target device_id, 0 = first connected */

/* ======================================================================== */
/* Inter-module API                                                          */
/* ======================================================================== */

/* host_vcp.c — VCP output + REPL async bracket + enum-to-string helpers. */
__attribute__((format(printf, 1, 2))) void vcp(const char* fmt, ...);
void vcp_bytes(const char* s, uint16_t n);
void repl_async_begin(void);
void repl_async_end(void);
const char* flight_state_name(uint8_t s);
const char* act_state_name(uint8_t s);
const char* precond_state_name(uint8_t s);
const char* host_cond_name(uint8_t c);
const char* ack_result_name(uint8_t r);
const char* dev_status_name(uint8_t s);

/* host_monitor.c — machine-readable frame/state monitor (`mon on`). */
void mon_rx_reset(void);
void mon_rx_bytes(const uint8_t* p, size_t n);
void mon_tx_frame(const uint8_t* bytes, size_t n);
void mon_snapshot(mon_state_t* s);
void mon_emit_state(const mon_state_t* s);
void mon_emit_hello(bool on);
void mon_tick(uint32_t now_ms);

/* host_transport.c — APEX UART (USART1) TX hook + RX drain. */
void on_core_tx(void* user, const uint8_t* bytes, size_t n);
void drain_apex_rx(uint32_t now_ms);

/* host_devtable.c — tracked-device table helpers. */
tracked_dev_t* dev_lookup(uint8_t device_id);
tracked_dev_t* dev_get_or_alloc(uint8_t device_id);
tracked_dev_t* first_connected(void);

/* host_activation.c — core + activation-host hooks and auto-start. */
void on_core_device_event(void* user,
                          uint8_t device_id,
                          apex_device_status_t status);
void on_act_capability(void* user,
                       uint8_t device_id,
                       const apex_activation_capability_t* cap);
void on_act_status(void* user,
                   uint8_t device_id,
                   const apex_activation_status_t* st);
void on_act_ack(void* user,
                uint8_t device_id,
                const apex_activation_ack_t* ack);
void on_act_display_text(void* user,
                         uint8_t device_id,
                         uint8_t target,
                         const char* text,
                         size_t text_len);
void on_phys_update(void* user,
                    uint8_t device_id,
                    const apex_phys_t* phys);
void auto_fire_preconditions(void);

/* COMMAND send with the §7.2 lost-ACK retransmit; `retx off` disables it. */
#define HOST_CMD_RETX_MS  300u
#define HOST_CMD_ATTEMPTS 3u
extern bool s_retx;
void host_cmd_send(uint8_t device_id, uint8_t command, uint8_t precondition_idx);
void host_cmd_tick(uint32_t now_ms);

/* host_flight.c — airframe model, output drive, flight-stage control, `run`. */
bool host_condition_met(uint8_t cond, uint16_t param);
void drive_conn_pin(uint8_t pin_num, bool level);
void recompute_outputs(void);
uint16_t aout_model_mv(void);
uint16_t aout_count_to_mv(uint16_t count);
void push_host_state(void);
void apply_airframe(bool on);
void apply_hb(bool on);
void apply_warn(uint8_t w);
void apply_stage(const char* name);
void run_tick(uint32_t now_ms);

/* host_repl.c — REPL line editor, command dispatch, diagnostics. */
void drain_repl_rx(void);
void print_diag(uint32_t now_ms);

#endif /* HOST_STATE_H */
