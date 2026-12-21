/*
 * host_state.c — definitions of the shared host-emulator model state.
 *
 * Every file-scope variable the emulator's modules share lives here, in one
 * place, so the ownership is unambiguous and the linkage is obvious. The
 * declarations (and the tunables/types) are in host_state.h.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

apex_host_t s_host;
apex_activation_host_t s_acthost;

/* APEX RX ring (USART1). */
DMA_BUF uint8_t s_apex_rx[APEX_RX_RING_LEN];
volatile uint16_t s_apex_rx_head;
volatile uint32_t s_apex_rx_recv;
uint16_t s_apex_rx_tail;
uint32_t g_apex_rx_total;
volatile bool s_apex_rx_reset_pending;
uint8_t  g_rxtap[32];
uint8_t  g_rxtap_len;

/* Monitor mode (`mon on`) state. */
bool     s_mon_on;
uint8_t  s_mon_tt_mask = 0xFFu;
uint8_t  s_mon_rx_buf[APEX_MAX_ENCODED_FRAME_LENGTH];
uint16_t s_mon_rx_len;
bool     s_mon_rx_ovf;
uint32_t s_mon_rx_drops;
uint32_t s_mon_masked;
uint32_t s_mon_ring_ovf;
uint32_t s_mon_bp;
bool     s_mon_rx_synced = true;   /* nothing received yet = frame boundary */
uint32_t s_mon_reported_drops;
uint32_t s_mon_reported_masked;
uint32_t s_mon_reported_ring_ovf;
uint32_t s_mon_reported_bp;
uint32_t s_mon_drop_ms;
mon_state_t s_mon_last;

/* REPL RX ring (USART2, ST-Link VCP). */
DMA_BUF uint8_t s_repl_rx[REPL_RX_RING_LEN];
volatile uint16_t s_repl_rx_head;
uint16_t s_repl_rx_tail;
char s_line[REPL_LINE_MAX];
uint16_t s_line_len;

/* Emulated host model. */
bool s_armed;
uint8_t s_throttle_pct;
apex_flight_state_t s_flight_state = APEX_FLIGHT_STATE_STANDBY;
bool s_auto = true;
bool s_diag_on;

bool s_airframe;
bool s_hb = true;
uint8_t s_warn;

/* Analog motor-current line (board DAC; see dac.h). */
bool s_aout_manual;
uint16_t s_aout_manual_count;
uint16_t s_power_w;

/* Manual GPIO override per connector pin (index 0 = Pin 3, 1 = Pin 4). */
bool s_gpio_manual[2];
bool s_gpio_manual_level[2];

tracked_dev_t s_devs[HOST_APP_MAX_TRACKED];

/* `run` sequencer. */
run_step_t s_run_step;
uint32_t s_run_step_ms;
uint8_t s_run_dev;
