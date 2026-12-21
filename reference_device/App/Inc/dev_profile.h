/*
 * dev_profile.h — the reference device's profile (precondition list plus four
 * settings) as plain data. No HAL and no APEX headers, so the flash profile
 * store (prof_store.c) builds and is tested on the PC as well.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef DEV_PROFILE_H
#define DEV_PROFILE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DEV_MAX_PRECOND 16u /* == APEX_ACTIVATION_MAX_PRECONDITIONS (checked in dev_state.h) */
#define DEV_LABEL_MAX   4u  /* OSD label; "<label> PEND" stays within 10 chars */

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

#ifdef __cplusplus
}
#endif

#endif /* DEV_PROFILE_H */
