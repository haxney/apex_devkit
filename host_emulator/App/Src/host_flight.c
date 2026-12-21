/*
 * host_flight.c — the emulated airframe: host-condition evaluation, connector
 * GPIO + analog-out drive, flight-stage control, and the hands-free `run`
 * conformance walk.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "host_state.h"

#include <string.h>

#include "dac.h"
#include "gpio.h"
#include "main.h"

#include "apex/apex_activation.h"
#include "apex/apex_core.h"
#include "apex/apex_host.h"

/* ======================================================================== */
/* Host-condition evaluation                                                 */
/* ======================================================================== */

/* Is the named host condition currently satisfied by the emulated airframe? */
bool host_condition_met(uint8_t cond, uint16_t param)
{
  switch (cond)
  {
    case APEX_ACT_PRECOND_PROPS_ON_GROUND:
      return s_armed;
    case APEX_ACT_PRECOND_PROPS_WITH_THROTTLE:
    {
      uint8_t thr = (param > 0u) ? (uint8_t)param : 1u;
      return s_armed && (s_throttle_pct >= thr);
    }
    case APEX_ACT_PRECOND_PROPS_ON_FLYING:
      return s_flight_state == APEX_FLIGHT_STATE_PROPS_ON_FLYING;
    default:
      /* HOVER / ALT_* / GPS_FIX / CUSTOM aren't evaluable from this simple
       * model — operator fires them by hand with `start`. */
      return false;
  }
}

/* ======================================================================== */
/* Output drive: connector GPIO lines + analog out (DAC)                     */
/* ======================================================================== */

void drive_conn_pin(uint8_t pin_num, bool level)
{
  GPIO_PinState s = level ? GPIO_PIN_SET : GPIO_PIN_RESET;
  if (pin_num == APEX_ACTIVATION_GPIO_PIN3)
  {
    HAL_GPIO_WritePin(APEX_GPIO_PIN3_PORT, APEX_GPIO_PIN3_PIN, s);
  }
  else if (pin_num == APEX_ACTIVATION_GPIO_PIN4)
  {
    HAL_GPIO_WritePin(APEX_GPIO_PIN4_PORT, APEX_GPIO_PIN4_PIN, s);
  }
}

/* Current-sense line voltage (mV) for the present power draw: the
 * offset-amp + sense-resistor model V = 300 mV + 0.5 mV/W. */
uint16_t aout_model_mv(void)
{
  uint32_t mv = AOUT_OFFSET_MV +
                (uint32_t)s_power_w * AOUT_MV_PER_W_NUM / AOUT_MV_PER_W_DEN;
  return (uint16_t)(mv > AOUT_VREF_MV ? AOUT_VREF_MV : mv);
}

static void update_aout(void)
{
  uint16_t count;
  if (s_aout_manual)
  {
    count = s_aout_manual_count;
  }
  else
  {
    /* Auto: current-sense line follows the emulated power draw. */
    count = (uint16_t)((uint32_t)aout_model_mv() * AOUT_FULL_COUNT / AOUT_VREF_MV);
  }
  HAL_DAC_SetValue(&hdac1, APEX_AOUT_DAC_CHANNEL, DAC_ALIGN_12B_R, count);
}

uint16_t aout_count_to_mv(uint16_t count)
{
  return (uint16_t)((uint32_t)count * AOUT_VREF_MV / AOUT_FULL_COUNT);
}

/* Recompute the two connector discrete lines from device GPIO bindings: assert
 * a line (at its declared active level) while the precondition it backs has its
 * host-condition satisfied or is already Running. Manual `gpio` overrides win.
 */
void recompute_outputs(void)
{
  /* desired[k]: should pin (k==0 -> Pin3, k==1 -> Pin4) be at its active level?
   */
  bool want_active[2] = {false, false};
  bool active_high[2] = {true, true};
  bool any_binding[2] = {false, false};

  for (uint8_t i = 0; i < HOST_APP_MAX_TRACKED; i++)
  {
    tracked_dev_t* d = &s_devs[i];
    if (!d->in_use || !d->has_cap) continue;

    for (uint8_t g = 0; g < d->cap.n_gpio_bindings; g++)
    {
      const apex_activation_gpio_map_t* gb = &d->cap.gpio_bindings[g];
      int k = (gb->pin == APEX_ACTIVATION_GPIO_PIN3)   ? 0
              : (gb->pin == APEX_ACTIVATION_GPIO_PIN4) ? 1
                                                       : -1;
      if (k < 0) continue;
      any_binding[k] = true;
      active_high[k] = gb->active_high;

      /* Does this precondition's host-condition hold (or is it Running)? */
      bool cond_holds = false;
      for (uint8_t j = 0; j < d->cap.n_host_conditions; j++)
      {
        if (d->cap.host_conditions[j].precondition_idx == gb->precondition_idx)
        {
          cond_holds =
              host_condition_met(d->cap.host_conditions[j].host_condition,
                                 d->cap.host_conditions[j].condition_param);
          break;
        }
      }
      uint8_t pst = (gb->precondition_idx < d->n_precond)
                        ? d->precond_states[gb->precondition_idx]
                        : APEX_PRECOND_NOT_STARTED;
      bool running = (pst == APEX_PRECOND_RUNNING);
      bool valid   = (pst == APEX_PRECOND_VALID);
      if (s_airframe)
      {
        /* airframe profile: assert while armed and the precondition is Running/Valid. */
        if (s_armed && (running || valid)) want_active[k] = true;
      }
      else if (cond_holds || running)
      {
        want_active[k] = true;
      }
    }
  }

  const uint8_t pin_num[2] = {APEX_ACTIVATION_GPIO_PIN3,
                              APEX_ACTIVATION_GPIO_PIN4};
  for (int k = 0; k < 2; k++)
  {
    if (s_gpio_manual[k])
    {
      drive_conn_pin(pin_num[k], s_gpio_manual_level[k]);
    }
    else if (any_binding[k])
    {
      /* logic level = active level when asserted, else the opposite. */
      bool level = want_active[k] ? active_high[k] : !active_high[k];
      drive_conn_pin(pin_num[k], level);
    }
    else
    {
      drive_conn_pin(pin_num[k], false); /* idle low when nothing uses it */
    }
  }

  update_aout();
}

/* ======================================================================== */
/* Flight-stage control                                                      */
/* ======================================================================== */

void push_host_state(void)
{
  apex_host_set_flight_state(&s_host, s_flight_state);
  /* Immediate broadcast, in addition to the 1 Hz — but honor `hb off`: when the
   * heartbeat is disabled the host must not emit HOST_STATE at all. The core
   * still holds the new flight state for the next broadcast / `hb on`. */
  if (s_hb) apex_host_send_host_state(&s_host);
}

/* `airframe on|off`: core host policy knobs; applied at the next DEVICE_INFO. */
void apply_airframe(bool on)
{
  s_airframe = on;
  s_host.cfg.supported_interfaces = on ? HOST_APP_IFACES_AIRFRAME : HOST_APP_IFACES_ALL;
  s_host.cfg.run_phys_provisional = on;
  s_host.cfg.phys_required = false;
}

/* `hb on|off`: HOST_STATE broadcast period; 0 disables it. */
void apply_hb(bool on)
{
  s_hb = on;
  s_host.cfg.host_state_period_ms = on ? HOST_APP_HOST_STATE_MS : 0u;
}

void apply_warn(uint8_t w)
{
  s_warn = w;
  apex_host_set_warnings(&s_host, w);
  if (s_hb) apex_host_send_host_state(&s_host); /* honor `hb off` (see push_host_state) */
}

/* Set the airframe to a logical stage and broadcast the new HOST_STATE. */
void apply_stage(const char* name)
{
  /* Manual GPIO overrides are cleared whenever the stage changes, so the
   * auto-drive logic takes back over. */
  s_gpio_manual[0] = s_gpio_manual[1] = false;

  if (strcmp(name, "standby") == 0)
  {
    s_armed = false;
    s_throttle_pct = 0;
    s_power_w = POWER_STANDBY_W;
    s_flight_state = APEX_FLIGHT_STATE_STANDBY;
  }
  else if (strcmp(name, "gnd") == 0)
  {
    s_armed = true;
    s_throttle_pct = 0;
    s_power_w = POWER_GND_W;
    s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_GND;
  }
  else if (strcmp(name, "throttle") == 0)
  {
    s_armed = true;
    if (s_throttle_pct == 0) s_throttle_pct = HOST_APP_DEFAULT_THROTTLE;
    s_power_w = POWER_THROTTLE_W;
    s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_GND;
  }
  else if (strcmp(name, "flying") == 0)
  {
    s_armed = true;
    if (s_throttle_pct == 0) s_throttle_pct = HOST_APP_DEFAULT_THROTTLE;
    s_power_w = POWER_FLYING_W;
    s_flight_state = APEX_FLIGHT_STATE_PROPS_ON_FLYING;
  }
  else
  {
    vcp("unknown stage '%s' (standby|gnd|throttle|flying)\r\n", name);
    return;
  }

  push_host_state();
  recompute_outputs();
  vcp("[stage] %s: armed=%u throttle=%u%% flight=%s\r\n",
      name,
      s_armed,
      s_throttle_pct,
      flight_state_name(s_flight_state));
}

/* ======================================================================== */
/* `run` — hands-free conformance walk                                       */
/* ======================================================================== */

void run_tick(uint32_t now_ms)
{
  if (s_run_step == RUN_IDLE) return;

  /* Time-gated steps advance after RUN_STEP_MS; the wait steps poll device
   * state with a timeout. s_run_step_ms == 0 means "act now". */
  bool elapsed = (s_run_step_ms != 0) &&
                 ((uint32_t)(now_ms - s_run_step_ms) >= RUN_STEP_MS);

  tracked_dev_t* target =
      (s_run_dev != 0) ? dev_lookup(s_run_dev) : first_connected();

  switch (s_run_step)
  {
    case RUN_WAIT_DISCOVERY:
      /* Don't start the walk until a device has actually registered (sent its
       * CAPABILITY). Discovery is asynchronous and can lag a fresh boot by a
       * second or two; walking blind here is what made earlier runs report a
       * spurious "dev absent". 15 s ceiling so a truly-absent device still ends. */
      if (target)
      {
        repl_async_begin();
        vcp("[run] device %u present (state=%s) -> starting walk\r\n",
            target->device_id, act_state_name(target->state));
        repl_async_end();
        s_run_step = RUN_STANDBY;
        s_run_step_ms = 0;
      }
      else if (s_run_step_ms != 0 &&
               (uint32_t)(now_ms - s_run_step_ms) >= 15000u)
      {
        repl_async_begin();
        vcp("[run] no device discovered after 15 s; aborting\r\n");
        repl_async_end();
        s_run_step = RUN_IDLE;
      }
      break;

    case RUN_STANDBY:
      repl_async_begin();
      vcp("[run] === conformance walk start ===\r\n");
      apply_stage("standby");
      repl_async_end();
      s_run_step = RUN_GND;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_GND:
      if (!elapsed) break;
      repl_async_begin();
      apply_stage("gnd");
      repl_async_end();
      s_run_step = RUN_THROTTLE;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_THROTTLE:
      if (!elapsed) break;
      repl_async_begin();
      apply_stage("throttle");
      repl_async_end();
      s_run_step = RUN_FLYING;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_FLYING:
      if (!elapsed) break;
      repl_async_begin();
      apply_stage("flying");
      repl_async_end();
      s_run_step = RUN_WAIT_READY;
      s_run_step_ms = now_ms ? now_ms : 1;
      break;

    case RUN_WAIT_READY:
      if (target && target->state == APEX_ACTIVATION_STATE_READY)
      {
        repl_async_begin();
        vcp("[run] dev %u READY -> SET_ENABLED\r\n", target->device_id);
        repl_async_end();
        host_cmd_send(target->device_id, APEX_ACT_CMD_SET_ENABLED, 0);
        s_run_step = RUN_WAIT_ENABLED;
        s_run_step_ms = now_ms ? now_ms : 1;
      }
      else if ((uint32_t)(now_ms - s_run_step_ms) >= RUN_WAIT_MS)
      {
        repl_async_begin();
        vcp("[run] timeout waiting for READY (dev %s, state=%s)\r\n",
            target ? "stuck" : "absent",
            target ? act_state_name(target->state) : "-");
        repl_async_end();
        s_run_step = RUN_DONE;
      }
      break;

    case RUN_WAIT_ENABLED:
      if (target && target->state == APEX_ACTIVATION_STATE_ENABLED)
      {
        repl_async_begin();
        vcp("[run] dev %u ENABLED -> TRIGGER\r\n", target->device_id);
        repl_async_end();
        host_cmd_send(target->device_id, APEX_ACT_CMD_TRIGGER, 0);
        s_run_step = RUN_DONE;
        s_run_step_ms = now_ms ? now_ms : 1;
      }
      else if ((uint32_t)(now_ms - s_run_step_ms) >= RUN_WAIT_MS)
      {
        repl_async_begin();
        vcp("[run] timeout waiting for ENABLED (state=%s)\r\n",
            target ? act_state_name(target->state) : "-");
        repl_async_end();
        s_run_step = RUN_DONE;
      }
      break;

    case RUN_DONE:
      repl_async_begin();
      vcp("[run] === walk complete ===\r\n");
      repl_async_end();
      s_run_step = RUN_IDLE;
      break;

    default:
      s_run_step = RUN_IDLE;
      break;
  }
}
