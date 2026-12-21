/*
 * apex_dev_app.c — APEX activation reference device: bring-up, transport,
 * activation hooks and the main tick. Boards: NUCLEO-G071RB, NUCLEO-H533RE.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "apex_dev_app.h"

#include <string.h>

#include "adc.h"
#include "dev_state.h"

/* DEVICE_INFO mass at boot. Override with --copt=-DAPP_MASS_GRAMS=<g>. */
#ifndef APP_MASS_GRAMS
#define APP_MASS_GRAMS 250u
#endif
#include "gpio.h"
#include "main.h"
#include "usart.h"

/* ------------------------------------------------------------------ */
/* Tunables                                                            */
/* ------------------------------------------------------------------ */

#define BUTTON_DEBOUNCE_MS 50u
#define ADC_PERIOD_MS      250u
#define TRIG_SRC_HOST      0u
#define TRIG_SRC_BUTTON    1u

#define RX_RING_LEN (2u * APEX_MAX_ENCODED_FRAME_LENGTH)
#define DMA_BUF __attribute__((aligned(4)))

/* ------------------------------------------------------------------ */
/* State                                                               */
/* ------------------------------------------------------------------ */

apex_device_t g_dev;
apex_activation_device_t g_act;
volatile uint32_t g_apex_tx_total;
volatile uint32_t g_apex_tx_fail;
uint32_t g_apex_rx_total;
volatile uint32_t g_apex_rx_errs;
uint8_t g_host_flight;
uint8_t g_host_warn;
bool g_host_state_seen;
uint16_t g_adc_mv;
bool g_tx_mute;
uint8_t g_ack_drop;

static DMA_BUF uint8_t s_rx[RX_RING_LEN];
static volatile uint16_t s_rx_head;
static uint16_t s_rx_tail;
static volatile bool s_rx_reset_pending;

static volatile bool s_btn_raw;
static uint32_t s_btn_last_ms;

static apex_activation_state_t s_last_state;
static uint32_t s_state_since_ms;                 /* when s_last_state was entered */
static uint32_t s_pre_since_ms[DEV_MAX_PRECOND];  /* when precondition i went Running */
static uint32_t s_adc_last_ms;

/* DISPLAY_TEXT push tracking (§6.8): last OSD string pushed per precondition
 * line and for the state banner, so we push only on change (latest-wins, and
 * within the class's 5 Hz/target cap). 0xFF = nothing pushed yet. */
static uint8_t s_disp_precond[DEV_MAX_PRECOND];
static apex_activation_state_t s_disp_state;

/* ------------------------------------------------------------------ */
/* HAL ISR callbacks                                                   */
/* ------------------------------------------------------------------ */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART1) {
    s_rx_head = (uint16_t)(Size % RX_RING_LEN);
  } else if (huart->Instance == USART2) {
    dev_repl_rx_event(Size);
  }
}

/* A UART error aborts the DMA reception: clear, reset and re-arm it. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  HAL_UART_AbortReceive(huart);
  if (huart->Instance == USART1) {
    g_apex_rx_errs++;
    s_rx_head = 0;
    s_rx_reset_pending = true; /* tail + monitor resync happen in the main loop */
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx, RX_RING_LEN);
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
  } else if (huart->Instance == USART2) {
    dev_repl_rx_error();
  }
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == APEX_BUTTON_GPIO_PIN) {
    s_btn_raw = true;
  }
}

/* ------------------------------------------------------------------ */
/* apex device hooks                                                   */
/* ------------------------------------------------------------------ */

/* `txmute` / `ackdrop` test hooks. The encoded header is COBS-transparent:
 * bytes[2] is traffic_type, bytes[5] the first payload byte (4 = ACK). */
static bool tx_dropped(const uint8_t *bytes, size_t n)
{
  if (g_tx_mute) return true;
  if (g_ack_drop && n > 5u && bytes[2] == (uint8_t)APEX_TRAFFIC_ACTIVATION && bytes[5] == 4u) {
    g_ack_drop--;
    dev_log("dropped one ACK (test hook), %u more to drop", g_ack_drop);
    return true;
  }
  return false;
}

static void on_dev_tx(void *user, const uint8_t *bytes, size_t n)
{
  (void)user;
  if (n == 0 || bytes == NULL) return;
  if (tx_dropped(bytes, n)) return;
  if (HAL_UART_Transmit(&huart1, (uint8_t *)bytes, (uint16_t)n, 50) == HAL_OK)
    g_apex_tx_total += (uint32_t)n;
  else
    g_apex_tx_fail++;
  dev_mon_tx_frame(bytes, n);
  dev_flog_tx_frame(bytes, n, HAL_GetTick());
}

static void on_dev_class_rx(void *user, const uint8_t *payload, size_t n)
{
  (void)user;
  apex_activation_device_on_rx(&g_act, payload, n);
}

static void on_dev_link_event(void *user, apex_device_link_state_t state)
{
  (void)user;
  static const char *const names[] = {"DISCOVERING", "PROVISIONAL", "CONNECTED", "REJECTED",
                                      "INCOMPATIBLE"};
  const char *name = ((unsigned)state < 5u) ? names[state] : "?";
  if (state == APEX_DEVICE_STATE_CONNECTED)
    dev_log("link -> %s id=%u", name, apex_device_get_id(&g_dev));
  else if (state == APEX_DEVICE_STATE_REJECTED)
    dev_log("link -> %s ack=0x%02x", name, apex_device_reject_reason(&g_dev));
  else
    dev_log("link -> %s", name);
  if (state != APEX_DEVICE_STATE_CONNECTED) g_host_state_seen = false;
}

static void on_dev_host_state(void *user, apex_flight_state_t flight_state, uint8_t warnings)
{
  (void)user;
  g_host_flight = (uint8_t)flight_state;
  g_host_warn = warnings;
  g_host_state_seen = true;
}

const char *dev_act_state_name(apex_activation_state_t s)
{
  switch (s) {
    case APEX_ACTIVATION_STATE_STANDBY: return "STANDBY";
    case APEX_ACTIVATION_STATE_VALIDATING: return "VALIDATING";
    case APEX_ACTIVATION_STATE_READY: return "READY";
    case APEX_ACTIVATION_STATE_ENABLING: return "ENABLING";
    case APEX_ACTIVATION_STATE_ENABLED: return "ENABLED";
    case APEX_ACTIVATION_STATE_DISABLING: return "DISABLING";
    case APEX_ACTIVATION_STATE_EXECUTING: return "EXECUTING";
    case APEX_ACTIVATION_STATE_EXHAUSTED: return "EXHAUSTED";
    case APEX_ACTIVATION_STATE_FAULT: return "FAULT";
    default: return "?";
  }
}

static void on_act_state_change(void *user, apex_activation_state_t s)
{
  (void)user;
  s_last_state = s;
  s_state_since_ms = HAL_GetTick();
  dev_log("state -> %s", dev_act_state_name(s));
}

static void on_act_execute(void *user, uint8_t source_idx)
{
  (void)user;
  dev_log("EXECUTING (source %u) -- %u ms action", source_idx, g_active.exec_ms);
}

static void on_act_executed(void *user, uint8_t source_idx)
{
  (void)user;
  (void)source_idx;
  if (g_act.activations_remaining == APEX_ACT_ACTIVATIONS_UNLIMITED)
    dev_log("action complete, remaining=inf");
  else
    dev_log("action complete, remaining=%u", g_act.activations_remaining);
}

static apex_status_t on_act_start_precondition(void *user, uint8_t idx)
{
  (void)user;
  dev_log("host started precond %u", idx);
  return APEX_OK;
}

static void on_act_precondition_change(void *user, uint8_t idx, apex_precond_state_t st)
{
  (void)user;
  static const char *const names[] = {"NotStarted", "Running", "Valid", "Failed"};
  if (idx >= DEV_MAX_PRECOND) return;
  if (st == APEX_PRECOND_RUNNING) s_pre_since_ms[idx] = HAL_GetTick();
  dev_log("precond %u (%s) -> %s", idx, g_active.pre[idx].label,
          ((unsigned)st < 4u) ? names[st] : "?");
}

/* Non-instant transitions: installed only when the profile gives the
 * transition a duration; poll_transitions() completes it. */
static void on_act_enable_begin(void *user)
{
  (void)user;
  dev_log("ENABLING -- %u ms", g_active.enable_ms);
}

static void on_act_disable_begin(void *user)
{
  (void)user;
  dev_log("DISABLING -- %u ms", g_active.disable_ms);
}

bool dev_app_pin_level(uint8_t pin)
{
  if (pin == APEX_ACTIVATION_GPIO_PIN3) {
    return HAL_GPIO_ReadPin(APEX_GPIO_PIN3_PORT, APEX_GPIO_PIN3_PIN) == GPIO_PIN_SET;
  }
  if (pin == APEX_ACTIVATION_GPIO_PIN4) {
    return HAL_GPIO_ReadPin(APEX_GPIO_PIN4_PORT, APEX_GPIO_PIN4_PIN) == GPIO_PIN_SET;
  }
  return false;
}

/* The swap jumper's pin as read now: 1 = fitted (low), 0 = not fitted, -1 =
 * this board has no swap jumper. For `diag`; boot uses swap_strap_fitted(). */
int dev_app_swap_jumper(void)
{
#ifdef APEX_SWAP_STRAP_GPIO_PIN
  return HAL_GPIO_ReadPin(APEX_SWAP_STRAP_GPIO_PORT, APEX_SWAP_STRAP_GPIO_PIN) == GPIO_PIN_RESET ? 1 : 0;
#else
  return -1;
#endif
}

/* True when the board has a swap strap and its jumper is fitted (reads low).
 * Three reads must agree, so a floating or bouncing pin does not swap. */
static bool swap_strap_fitted(void)
{
#ifdef APEX_SWAP_STRAP_GPIO_PIN
  for (int i = 0; i < 3; i++) {
    if (HAL_GPIO_ReadPin(APEX_SWAP_STRAP_GPIO_PORT, APEX_SWAP_STRAP_GPIO_PIN) != GPIO_PIN_RESET) return false;
    HAL_Delay(1);
  }
  return true;
#else
  return false; /* this board has no swap strap */
#endif
}

/* Re-initialise USART1 with or without the TX/RX pin swap; restart the RX ring. */
bool dev_app_uart_swap(bool on)
{
  HAL_UART_AbortReceive(&huart1);
  huart1.AdvancedInit.AdvFeatureInit = on ? UART_ADVFEATURE_SWAP_INIT : UART_ADVFEATURE_NO_INIT;
  huart1.AdvancedInit.Swap = on ? UART_ADVFEATURE_SWAP_ENABLE : UART_ADVFEATURE_SWAP_DISABLE;
  bool ok = (HAL_UART_Init(&huart1) == HAL_OK);
  s_rx_head = 0;
  s_rx_reset_pending = true;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx, RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
  return ok;
}

bool dev_app_uart_swapped(void)
{
  return READ_BIT(huart1.Instance->CR2, USART_CR2_SWAP) != 0u;
}

/* Read the connector line for `pin`: Pin 3 -> PB3, Pin 4 -> PB5. */
static bool on_act_gpio_read(void *user, uint8_t pin)
{
  (void)user;
  return dev_app_pin_level(pin);
}

/* ------------------------------------------------------------------ */
/* Activation device (re)creation                                      */
/* ------------------------------------------------------------------ */

void dev_app_rebuild(void)
{
  /* CAPABILITY is fixed per session: announce RESET_REQUEST and re-discover.
   * No-op when no session is up. */
  (void)apex_device_request_reenumeration(&g_dev);

  apex_activation_device_caps_t caps;
  dev_config_build_caps(&g_active, &caps);

  apex_activation_device_hooks_t hooks = {0};
  hooks.on_state_change = on_act_state_change;
  hooks.on_execute_request = on_act_execute;
  hooks.on_executed = on_act_executed;
  hooks.on_start_precondition = on_act_start_precondition;
  hooks.on_precondition_change = on_act_precondition_change;
  hooks.gpio_read = on_act_gpio_read;
  if (g_active.enable_ms) hooks.on_enable_begin = on_act_enable_begin;
  if (g_active.disable_ms) hooks.on_disable_begin = on_act_disable_begin;
  if (apex_activation_device_init(&g_act, &g_dev, &caps, &hooks) != APEX_OK) {
    dev_log("activation init rejected the profile");
  }

  s_last_state = APEX_ACTIVATION_STATE_STANDBY;
  s_state_since_ms = HAL_GetTick();
  memset(s_pre_since_ms, 0, sizeof(s_pre_since_ms));
  memset(s_disp_precond, 0xFF, sizeof(s_disp_precond));
  s_disp_state = (apex_activation_state_t)0;
}

/* ------------------------------------------------------------------ */
/* Polls                                                               */
/* ------------------------------------------------------------------ */

static void drain_rx(uint32_t now_ms)
{
  if (s_rx_reset_pending) {
    s_rx_reset_pending = false;
    s_rx_tail = s_rx_head;
    dev_mon_rx_reset();
    dev_flog_rx_reset(now_ms);
    return;
  }
  uint16_t head = s_rx_head;
  if (head == s_rx_tail) return;
  g_apex_rx_total += (uint16_t)((head - s_rx_tail + RX_RING_LEN) % RX_RING_LEN);
  if (head > s_rx_tail) {
    dev_mon_rx_bytes(&s_rx[s_rx_tail], (size_t)(head - s_rx_tail));
    dev_flog_rx_bytes(&s_rx[s_rx_tail], (size_t)(head - s_rx_tail), now_ms);
    apex_device_feed_rx(&g_dev, &s_rx[s_rx_tail], (size_t)(head - s_rx_tail), now_ms);
  } else {
    dev_mon_rx_bytes(&s_rx[s_rx_tail], (size_t)(RX_RING_LEN - s_rx_tail));
    dev_flog_rx_bytes(&s_rx[s_rx_tail], (size_t)(RX_RING_LEN - s_rx_tail), now_ms);
    apex_device_feed_rx(&g_dev, &s_rx[s_rx_tail], (size_t)(RX_RING_LEN - s_rx_tail), now_ms);
    if (head > 0) {
      dev_mon_rx_bytes(&s_rx[0], (size_t)head);
      dev_flog_rx_bytes(&s_rx[0], (size_t)head, now_ms);
      apex_device_feed_rx(&g_dev, &s_rx[0], (size_t)head, now_ms);
    }
  }
  s_rx_tail = head;
}

static void poll_button(uint32_t now_ms)
{
  if (!s_btn_raw) return;
  if (s_btn_last_ms != 0 && (uint32_t)(now_ms - s_btn_last_ms) < BUTTON_DEBOUNCE_MS) {
    s_btn_raw = false;
    return;
  }
  s_btn_raw = false;
  s_btn_last_ms = now_ms ? now_ms : 1u;
  /* EXHAUSTED or FAULT: B1 reloads the device instead of triggering. */
  if (s_last_state == APEX_ACTIVATION_STATE_EXHAUSTED ||
      s_last_state == APEX_ACTIVATION_STATE_FAULT) {
    dev_log("button -> rearm (was %s)", dev_act_state_name(s_last_state));
    dev_app_rebuild();
    return;
  }
  dev_log("button -> trigger source %u", TRIG_SRC_BUTTON);
  apex_activation_device_trigger(&g_act, TRIG_SRC_BUTTON);
}

/* Timer-backed preconditions latch Valid `ms` after they went Running. Reads
 * the clock itself: the hook's stamp can be newer than the tick's snapshot,
 * and an elapsed time taken from the older value would wrap. */
static void poll_preconditions(void)
{
  const uint32_t now_ms = HAL_GetTick();
  for (uint8_t i = 0; i < g_active.n; i++) {
    const dev_precond_cfg_t *pc = &g_active.pre[i];
    if (pc->src != DEV_SRC_TIMER) continue;
    if (g_act.precondition_states[i] != APEX_PRECOND_RUNNING) continue;
    if ((uint32_t)(now_ms - s_pre_since_ms[i]) < pc->ms) continue;
    apex_activation_device_precondition_pass(&g_act, i);
  }
}

/* Finish the timed states: EXECUTING after exec_ms, and the non-instant
 * ENABLING / DISABLING transitions after their declared durations. */
static void poll_transitions(void)
{
  uint32_t in_state = (uint32_t)(HAL_GetTick() - s_state_since_ms);
  switch (s_last_state) {
    case APEX_ACTIVATION_STATE_EXECUTING:
      if (in_state >= g_active.exec_ms) apex_activation_device_complete_execution(&g_act);
      break;
    case APEX_ACTIVATION_STATE_ENABLING:
      if (in_state >= g_active.enable_ms) apex_activation_device_transition_complete(&g_act);
      break;
    case APEX_ACTIVATION_STATE_DISABLING:
      if (in_state >= g_active.disable_ms) apex_activation_device_transition_complete(&g_act);
      break;
    default:
      break;
  }
}

static void poll_adc(uint32_t now_ms)
{
  if ((uint32_t)(now_ms - s_adc_last_ms) < ADC_PERIOD_MS) return;
  s_adc_last_ms = now_ms;
  uint16_t mv = 0;
  if (adc_read_mv(&mv)) g_adc_mv = mv;
}

/* Push DISPLAY_TEXT (§6.8) on change: "<label> PEND|RUN|OK|FAIL" per
 * precondition, and the activation state on banner 0xF0. A push refused by
 * the 5 Hz rate cap is retried on a later tick. */
static void poll_display(void)
{
  static const char *const suffix[] = {"PEND", "RUN", "OK", "FAIL"};
  if (apex_device_link_state(&g_dev) != APEX_DEVICE_STATE_CONNECTED) {
    /* Host display caps reset on re-discovery; force a full re-push next time. */
    memset(s_disp_precond, 0xFF, sizeof(s_disp_precond));
    s_disp_state = (apex_activation_state_t)0;
    return;
  }
  for (uint8_t i = 0; i < g_active.n; i++) {
    uint8_t st = g_act.precondition_states[i];
    if (st > APEX_PRECOND_FAILED || st == s_disp_precond[i]) continue;
    char text[DEV_LABEL_MAX + 6u];
    size_t n = strlen(g_active.pre[i].label);
    memcpy(text, g_active.pre[i].label, n);
    text[n] = ' ';
    strcpy(&text[n + 1u], suffix[st]);
    if (apex_activation_device_push_text(&g_act, i, text) == APEX_OK) s_disp_precond[i] = st;
  }
  if (s_last_state != s_disp_state) {
    if (apex_activation_device_push_text(&g_act, APEX_ACT_DISPLAY_TARGET_BANNER_MIN,
                                         dev_act_state_name(s_last_state)) == APEX_OK)
      s_disp_state = s_last_state;
  }
}

static void set_led(bool on)
{
  HAL_GPIO_WritePin(APEX_LED_GPIO_PORT, APEX_LED_GPIO_PIN,
                    on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void update_led(uint32_t now_ms)
{
  switch (s_last_state) {
    case APEX_ACTIVATION_STATE_VALIDATING: set_led((now_ms % 2000u) < 50u); break;
    case APEX_ACTIVATION_STATE_READY:      set_led((now_ms / 500u) & 1u); break;
    case APEX_ACTIVATION_STATE_ENABLING:
    case APEX_ACTIVATION_STATE_DISABLING:  set_led((now_ms / 250u) & 1u); break;
    case APEX_ACTIVATION_STATE_ENABLED:    set_led(true); break;
    case APEX_ACTIVATION_STATE_EXECUTING:  set_led((now_ms / 100u) & 1u); break;
    default:                               set_led(false); break;
  }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

void apex_dev_app_init(void)
{
  dev_repl_init();
  dev_flog_init();

  apex_device_cfg_t dcfg = {0};
  dcfg.device_class = APEX_TRAFFIC_ACTIVATION;
  dcfg.interface_flags = APEX_INTERFACE_FLAG_GPIO;
  /* §3.2.1: DEVICE_INFO now declares a real payload mass (never 0). Class
   * version defaults to 1..1 (leaving class_version_min/max at 0). */
  dcfg.mass_grams = APP_MASS_GRAMS; /* the REPL's `mass` changes it until reset */
  /* §3.2.10: optional physical declaration answered on PHYS_REQUEST. A
   * representative solid ~60x40x30 mm, 250 g payload: moments about the dovetail
   * datum in g.cm2, CG 20 mm up the +Z axis, products of inertia ~0 (symmetric).
   * mass_grams here is ignored at init (DEVICE_INFO's mass is authoritative). */
  dcfg.has_phys = true;
  dcfg.phys.cg_offset_x_mm = 0;
  dcfg.phys.cg_offset_y_mm = 0;
  dcfg.phys.cg_offset_z_mm = 20;
  dcfg.phys.ixx = 521;
  dcfg.phys.iyy = 938;
  dcfg.phys.izz = 1083;
  dcfg.phys.pxy = 0;
  dcfg.phys.pxz = 0;
  dcfg.phys.pyz = 0;
  dcfg.tx = on_dev_tx;
  dcfg.on_class_rx = on_dev_class_rx;
  dcfg.on_link_event = on_dev_link_event;
  dcfg.on_host_state = on_dev_host_state;
  apex_device_init(&g_dev, &dcfg);

  dev_prof_boot(&g_active); /* the saved boot slot, else the built-in default */
  g_staged = g_active;
  dev_app_rebuild();

  s_rx_head = s_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_rx, RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);

  if (swap_strap_fitted()) {
    bool ok = dev_app_uart_swap(true);
    dev_log("swap jumper fitted (CN10-19/20): APEX UART TX/RX %s",
            ok ? "swapped" : "swap FAILED");
  }
}

void apex_dev_app_tick(void)
{
  const uint32_t now_ms = HAL_GetTick();
  drain_rx(now_ms);
  dev_repl_tick(now_ms);
  poll_button(now_ms);
  poll_preconditions();
  poll_transitions();
  poll_adc(now_ms);
  poll_display();
  apex_device_tick(&g_dev, now_ms);
  apex_activation_device_tick(&g_act, now_ms);
  update_led(now_ms);
  dev_flog_tick(now_ms);
}
