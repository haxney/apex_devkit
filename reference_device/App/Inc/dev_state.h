/*
 * dev_state.h — declarations shared by the reference-device App layer
 * (apex_dev_app.c, dev_config.c, dev_repl.c).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef DEV_STATE_H
#define DEV_STATE_H

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_device.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Board identity for the banner and the #MON handshake (-DSTM32H533xx comes
 * from //platforms). */
#if defined(STM32H533xx)
#define DEV_APP_BOARD_NAME "NUCLEO-H533RE"
#define DEV_APP_BOARD_TAG  "H533"
#else
#define DEV_APP_BOARD_NAME "NUCLEO-G071RB"
#define DEV_APP_BOARD_TAG  "G071"
#endif

/* ------------------------------------------------------------------ */
/* Device profile                                                      */
/* ------------------------------------------------------------------ */

#define DEV_MAX_PRECOND APEX_ACTIVATION_MAX_PRECONDITIONS
#define DEV_LABEL_MAX   4u /* OSD label; "<label> PEND" stays within 10 chars */

/* How a precondition goes Running -> Valid. */
typedef enum {
  DEV_SRC_TIMER = 0, /* device-local: Valid `ms` after it starts Running */
  DEV_SRC_GPIO,      /* connector Pin 3/4 held at its active level for `ms` */
  DEV_SRC_MANUAL,    /* operator: `pass <i>` / `fail <i>` on the REPL */
} dev_src_t;

typedef struct {
  char     label[DEV_LABEL_MAX + 1u];
  uint8_t  src;          /* dev_src_t */
  bool     start_auto;   /* true: auto-start on connect; false: host START_PRECONDITION */
  uint8_t  pin;          /* DEV_SRC_GPIO: connector pin 3 or 4 */
  bool     active_high;  /* DEV_SRC_GPIO: active level */
  uint32_t ms;           /* TIMER: duration; GPIO: stable time */
  uint8_t  cond;         /* apex_activation_host_condition_t; NONE = no binding declared */
  uint16_t param;        /* condition_param */
  bool     auto_trigger; /* host fires START_PRECONDITION autonomously */
} dev_precond_cfg_t;

typedef struct {
  uint8_t  n;                          /* 0..DEV_MAX_PRECOND */
  dev_precond_cfg_t pre[DEV_MAX_PRECOND];
  uint8_t  activations;                /* initial budget; 0xFF = unlimited */
  uint16_t exec_ms;                    /* EXECUTING duration */
  uint16_t enable_ms;                  /* 0 = instant enable */
  uint16_t disable_ms;                 /* 0 = instant disable */
} dev_profile_t;

extern dev_profile_t g_active; /* what the device currently advertises */
extern dev_profile_t g_staged; /* edits pending `apply` */

void dev_config_defaults(dev_profile_t* p);
bool dev_config_preset(dev_profile_t* p, const char* name);
const char* dev_config_preset_names(void);
/* Apply `key=value` tokens to one precondition. On error returns false and
 * points *err at a static message. */
bool dev_config_parse_pre(dev_precond_cfg_t* pc, int argc, char* argv[], const char** err);
/* Whole-profile sanity check before `apply`. */
bool dev_config_validate(const dev_profile_t* p, const char** err);
void dev_config_build_caps(const dev_profile_t* p, apex_activation_device_caps_t* caps);
bool dev_config_dirty(void);
/* `#CFG` + `#PRE` lines, readable by people and by the dashboard. */
void dev_config_print(const char* which, const dev_profile_t* p);
const char* dev_src_name(uint8_t src);
const char* dev_cond_name(uint8_t cond);

/* ------------------------------------------------------------------ */
/* App core (apex_dev_app.c)                                           */
/* ------------------------------------------------------------------ */

extern apex_device_t g_dev;
extern apex_activation_device_t g_act;
extern volatile uint32_t g_apex_tx_total; /* APEX bytes handed to TX */
extern volatile uint32_t g_apex_tx_fail;  /* HAL_UART_Transmit failures */
extern uint32_t g_apex_rx_total;          /* APEX bytes drained from the RX ring */
extern volatile uint32_t g_apex_rx_errs;  /* UART error recoveries (overrun/framing/noise) */
extern uint8_t  g_host_flight;            /* last HOST_STATE flight_state */
extern uint8_t  g_host_warn;              /* last HOST_STATE warnings */
extern bool     g_host_state_seen;
extern uint16_t g_adc_mv;                 /* latest motor-current read */
extern bool     g_tx_mute;                /* test hook: drop every APEX TX frame */
extern uint8_t  g_ack_drop;               /* test hook: activation ACKs still to drop */

/* Re-create the activation device from g_active with fresh state; announces
 * RESET_REQUEST if a session is up. */
void dev_app_rebuild(void);
bool dev_app_pin_level(uint8_t pin);
/* Swap the APEX UART's TX/RX pins in the USART (for a straight-through cable). */
bool dev_app_uart_swap(bool on);
bool dev_app_uart_swapped(void);
const char* dev_act_state_name(apex_activation_state_t s);

/* ------------------------------------------------------------------ */
/* VCP / REPL / monitor (dev_repl.c)                                   */
/* ------------------------------------------------------------------ */

void vcp(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void vcp_bytes(const char* s, uint16_t n);
/* One bracketed, unsolicited "[apex_dev] ..." line (keeps the prompt intact). */
void dev_log(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

void dev_repl_init(void);
void dev_repl_rx_event(uint16_t size); /* USART2 idle/DMA event (ISR) */
void dev_repl_rx_error(void);          /* USART2 error recovery (ISR) */
void dev_repl_tick(uint32_t now_ms);

void dev_mon_rx_bytes(const uint8_t* p, size_t n); /* APEX RX tap */
void dev_mon_tx_frame(const uint8_t* p, size_t n); /* APEX TX tap */
void dev_mon_rx_reset(void);

/* ------------------------------------------------------------------ */
/* Flight log (dev_flog.c; NUCLEO-H533RE only, stubs elsewhere)        */
/* ------------------------------------------------------------------ */

void dev_flog_init(void);
void dev_flog_tick(uint32_t now_ms);
void dev_flog_rx_bytes(const uint8_t* p, size_t n, uint32_t now_ms); /* APEX RX tap */
void dev_flog_rx_reset(uint32_t now_ms);                             /* UART error */
void dev_flog_tx_frame(const uint8_t* p, size_t n, uint32_t now_ms); /* APEX TX tap */
void dev_flog_cmd(int argc, char* argv[]);                           /* REPL `flog` */
void dev_flog_status_line(void);                                     /* for `status` */

#ifdef __cplusplus
}
#endif

#endif /* DEV_STATE_H */
