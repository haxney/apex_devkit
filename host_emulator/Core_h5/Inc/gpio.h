/* gpio.h — pin map for the APEX host emulator on NUCLEO-H533RE.
 *
 * The Arduino-header *landing* is the same as the G071/G491 builds (D0/D1 =
 * APEX UART, D3/D4 = connector Pin 3/Pin 4), so the App layer is unchanged.
 * The MCU pins behind D0/D1 differ on this board (PB15/PB14 rather than
 * PC5/PC4). The motor-current DAC is on D13 (PA5) here, not A2: PA4 is not on
 * any header of this board, so there is no LED heartbeat (LD2 shares PA5).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* No heartbeat LED: LD2 is on PA5, which carries the motor-current DAC on this
 * board. APEX_LED_GPIO_PORT is left undefined so the App skips the blink. */

/* On-board user button B1. On the NUCLEO-H533RE it is ACTIVE-HIGH (external
 * pull-down; pressed = VDD) — the opposite of the G0/G4 Nucleo-64 boards — so
 * gpio.c arms the rising edge and forwards it to the App's press hook. */
#define APEX_BUTTON_GPIO_PORT GPIOC
#define APEX_BUTTON_GPIO_PIN  GPIO_PIN_13

/* APEX connector discrete-IO lines (Core §2: Pin 3 / Pin 4). This board plays
 * the carrier, so they are push-pull OUTPUTS that the device under test reads.
 * Wire host D3 (PB3) -> device D3, host D4 (PB5) -> device D4, plus ground. */
#define APEX_GPIO_PIN3_PORT GPIOB
#define APEX_GPIO_PIN3_PIN  GPIO_PIN_3
#define APEX_GPIO_PIN4_PORT GPIOB
#define APEX_GPIO_PIN4_PIN  GPIO_PIN_5

/* APEX connector Pin 1 (motor-current analog line) is emulated on DAC1_OUT2
 * (PA5 = Arduino D13 = ST morpho CN10 pin 11); see dac.h. */

void MX_GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H__ */
