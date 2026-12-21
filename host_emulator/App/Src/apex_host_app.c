/*
 * apex_host_app.c — APEX host emulator top level: bring-up, the main tick, and
 * the HAL ISR callbacks.
 *
 * Plays the role of an APEX *host* (the drone / flight controller) so payload
 * devices can be exercised for conformance. The focus is activation-class
 * devices: the emulator discovers a device, reads its CAPABILITY
 * (preconditions, GPIO bindings, host-condition bindings), walks the airframe
 * through its flight stages, and fires the matching host actions —
 * START_PRECONDITION, SET_ENABLED, TRIGGER — while logging everything
 * verbosely.
 *
 * It is the mirror image of the reference device (reference_device/); wire the
 * two together for an end-to-end loopback.
 *
 * The app is split across focused translation units that share host_state.h:
 *   host_vcp        — VCP output, async bracket, enum-to-string helpers.
 *   host_monitor    — monitor mode (`mon on`) records for tools/.
 *   host_transport  — APEX UART (USART1) TX hook + RX drain.
 *   host_devtable   — tracked-device table.
 *   host_activation — core + activation-host hooks, auto-start.
 *   host_flight     — airframe model, output drive, stage control, `run`.
 *   host_repl       — REPL line editor, command dispatch, diagnostics.
 *   host_state      — definitions of the shared host-model state.
 *
 * Board: NUCLEO-G071RB (STM32G0) / G491RE / H533RE. Transport:
 *   - APEX UART:  USART1 at 115 200 bps, to the device.
 *   - REPL + log: USART2 (ST-Link VCP) at 115 200 bps.
 * RX is DMA into plain-SRAM ring buffers drained by the main loop; TX is
 * blocking.
 *
 * Outputs that emulate the airframe wiring:
 *   - Connector Pin 3 / Pin 4 discrete lines (push-pull). Asserted while a
 *     GPIO-backed precondition's host-condition holds.
 *   - Connector Pin 1 motor-current analog line: a real hardware DAC
 *     (PA4 on the G0/G4, PA5/D13 on the H533; see dac.h), 0..3.3 V,
 *     tracking throttle by default.
 *
 * "Host conditions" (the logical flight states this walks through):
 *   PROPS_ON_GROUND     — FC armed, props at idle.
 *   PROPS_WITH_THROTTLE — FC armed and throttle >= the device's % threshold.
 *   PROPS_ON_FLYING     — HOST_STATE == PROPS_ON_FLYING.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */

#include "apex_host_app.h"

#include "host_state.h"

#include "dac.h"
#include "gpio.h"
#include "main.h"
#include "usart.h"

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_host.h"

/* ======================================================================== */
/* HAL ISR callbacks                                                         */
/* ======================================================================== */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    /* Maintain a cumulative received-byte count the main loop can't: this ISR
     * preempts the (possibly blocked) drain, so recv stays accurate even when a
     * fast stream laps the ring. The half-transfer interrupt is left enabled
     * (see init) so this fires every half-buffer and the delta never spans a
     * full lap — which the position-modulo-LEN head alone could not detect. */
    uint16_t h = (uint16_t)(Size % APEX_RX_RING_LEN);
    s_apex_rx_recv += (uint16_t)((h - s_apex_rx_head + APEX_RX_RING_LEN) % APEX_RX_RING_LEN);
    s_apex_rx_head = h;
  }
  else if (huart->Instance == USART2)
  {
    s_repl_rx_head = (uint16_t)(Size % REPL_RX_RING_LEN);
  }
}

/* A UART error (overrun/framing/noise — e.g. a floating line before the device
 * powers up) aborts the in-flight DMA reception. Clear, reset and re-arm so the
 * link recovers and power-on order does not matter. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  HAL_UART_AbortReceive(huart);

  if (huart->Instance == USART1)
  {
    s_apex_rx_head = 0;
    s_apex_rx_recv = 0;
    /* Defer the monitor-frame reset + counter resync to the main loop: doing it
     * here would race the non-atomic mon_rx_byte running in drain_apex_rx. */
    s_apex_rx_reset_pending = true;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_apex_rx, APEX_RX_RING_LEN);
    /* HT left enabled: the RX-byte counter needs an event every half-buffer. */
  }
  else if (huart->Instance == USART2)
  {
    s_repl_rx_head = 0;
    s_repl_rx_tail = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_repl_rx, REPL_RX_RING_LEN);
    __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
  }
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == APEX_BUTTON_GPIO_PIN)
  {
    /* Button: a convenience "advance" — kick off the auto walk if idle. The
     * main loop reads run state; setting the step here is a single-word write.
     */
    if (s_run_step == RUN_IDLE)
    {
      s_run_dev = 0;
      s_run_step_ms = HAL_GetTick();
      if (s_run_step_ms == 0) s_run_step_ms = 1;
      s_run_step = RUN_WAIT_DISCOVERY; /* wait for a device, then walk */
    }
  }
}

/* ======================================================================== */
/* Init                                                                      */
/* ======================================================================== */

static void print_banner(void)
{
  vcp("\r\n");
  vcp("=========================================================\r\n");
  vcp(" APEX host emulator  (" HOST_APP_BOARD_NAME ")\r\n");
  vcp(" sysclk=%u Hz   APEX=USART1 115200   REPL=this VCP\r\n",
      (unsigned)HAL_RCC_GetSysClockFreq());
  vcp(" Type 'help' for commands.\r\n");
  vcp("=========================================================\r\n");
}

void apex_host_app_init(void)
{
  /* Motor-current DAC: start at 0 V (motor idle). */
  HAL_DAC_Start(&hdac1, APEX_AOUT_DAC_CHANNEL);
  HAL_DAC_SetValue(&hdac1, APEX_AOUT_DAC_CHANNEL, DAC_ALIGN_12B_R, 0);

  /* Core host. Grant every interface; `airframe on` narrows the set. */
  apex_host_cfg_t hcfg = {0};
  hcfg.supported_interfaces = HOST_APP_IFACES_ALL;
  hcfg.host_state_period_ms = HOST_APP_HOST_STATE_MS;
  hcfg.tx = on_core_tx;
  hcfg.on_device_event = on_core_device_event;
  hcfg.on_phys_update = on_phys_update; /* v1: unsolicited/queried PHYS_INFO */
  apex_host_init(&s_host, &hcfg);
  apex_host_set_flight_state(&s_host, s_flight_state);

  /* Activation host — auto-registers the ACTIVATION class handler with the
   * core. */
  apex_activation_host_hooks_t ahooks = {0};
  ahooks.on_capability = on_act_capability;
  ahooks.on_status = on_act_status;
  ahooks.on_ack = on_act_ack;
  ahooks.on_display_text = on_act_display_text; /* v1: replaces PRECOND_INFO */
  apex_activation_host_init(&s_acthost, &s_host, &ahooks);

  /* Start both RX rings. USART1 keeps its DMA half-transfer interrupt enabled so
   * the RX-byte counter in HAL_UARTEx_RxEventCallback gets an event every
   * half-buffer and never miscounts a lap under a fast stream. */
  s_apex_rx_head = s_apex_rx_tail = 0;
  s_apex_rx_recv = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1, s_apex_rx, APEX_RX_RING_LEN);

  s_repl_rx_head = s_repl_rx_tail = 0;
  HAL_UARTEx_ReceiveToIdle_DMA(&huart2, s_repl_rx, REPL_RX_RING_LEN);
  __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);

  print_banner();
  vcp("apex> ");
}

/* ======================================================================== */
/* Main tick                                                                 */
/* ======================================================================== */

void apex_host_app_tick(void)
{
  const uint32_t now_ms = HAL_GetTick();

  drain_apex_rx(now_ms);
  drain_repl_rx();
  run_tick(now_ms);

  if (s_auto) auto_fire_preconditions();
  host_cmd_tick(now_ms); /* §7.2 lost-ACK retransmit */
  recompute_outputs();

  apex_host_tick(&s_host, now_ms);

  mon_tick(now_ms); /* monitor mode: #ST on host-model change, #DROP counters */

  /* Periodic link-diagnostic snapshot. Off by default (it buries the protocol
   * and OSD logs); `diag on` enables the 2 s auto-print, `diag` prints one. */
  static uint32_t s_diag_ms;
  if (s_diag_on && (uint32_t)(now_ms - s_diag_ms) >= 2000u)
  {
    s_diag_ms = now_ms;
    repl_async_begin(); /* async context: preserve the operator's input line */
    print_diag(now_ms);
    repl_async_end();
  }

#ifdef APEX_LED_GPIO_PORT
  /* LED heartbeat: 1 Hz so we can see the board is alive. (The H533 build has
   * no LED: its LD2 pin carries the motor-current DAC.) */
  HAL_GPIO_WritePin(APEX_LED_GPIO_PORT,
                    APEX_LED_GPIO_PIN,
                    ((now_ms / 500u) & 1u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}
