/* gpio.h — pin map for the APEX reference device on NUCLEO-H533RE. Arduino
 * header positions match the G071 build; PB1 (ADC) is Arduino A2.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __GPIO_H__
#define __GPIO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* On-board LD2 (green) — activation-state indicator. */
#define APEX_LED_GPIO_PORT GPIOA
#define APEX_LED_GPIO_PIN  GPIO_PIN_5

/* User button B1 — HARDWARE_INPUT trigger source. Active-high on this board
 * (the G0 Nucleo-64's is active-low), so gpio.c arms the rising edge. */
#define APEX_BUTTON_GPIO_PORT GPIOC
#define APEX_BUTTON_GPIO_PIN  GPIO_PIN_13

/* APEX connector Pin 3 / Pin 4: inputs with pull-down, driven by the host.
 * Arduino D3 (PB3) / D4 (PB5). */
#define APEX_GPIO_PIN3_PORT GPIOB
#define APEX_GPIO_PIN3_PIN  GPIO_PIN_3
#define APEX_GPIO_PIN4_PORT GPIOB
#define APEX_GPIO_PIN4_PIN  GPIO_PIN_5

/* UART swap strap: PC6 = ST morpho CN10 pin 19, beside GND on pin 20
 * (UM3121 Table 17). Input with pull-up, read once at power-up: a jumper
 * across CN10-19/20 pulls it low and swaps the APEX UART's TX/RX, for a
 * straight-through cable. No jumper = no swap. */
#define APEX_SWAP_STRAP_GPIO_PORT GPIOC
#define APEX_SWAP_STRAP_GPIO_PIN  GPIO_PIN_6

/* APEX connector Pin 1 (motor-current analog line) is read on ADC1_INP18
 * (PB1 = Arduino A2 = ST morpho CN7 pin 32); see adc.h. */

void MX_GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H__ */
