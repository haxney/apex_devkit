/*
 * gpio.c — GPIO bring-up for the APEX reference device (NUCLEO-H533RE).
 *
 *   PA5   — LD2 (green LED, active high) — activation-state indicator
 *   PC13  — B1 user button (ACTIVE-HIGH on this board; rising-edge EXTI13)
 *           — HARDWARE_INPUT trigger
 *   PB3   — APEX connector Pin 3 (input, pull-down, Arduino D3) — host drives it
 *   PB5   — APEX connector Pin 4 (input, pull-down, Arduino D4) — host drives it
 *   PB14/PB15 — USART1 (APEX UART, Arduino D1/D0; configured in usart.c)
 *   PA2/PA3   — USART2 (ST-Link VCP REPL + log; configured in usart.c)
 *   PB1   — ADC1_INP5, motor-current analog input (configured in adc.c)
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "gpio.h"

void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* LD2 (PA5) — push-pull output, initially off. */
  HAL_GPIO_WritePin(APEX_LED_GPIO_PORT, APEX_LED_GPIO_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = APEX_LED_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(APEX_LED_GPIO_PORT, &GPIO_InitStruct);

  /* PB3 / PB5 — connector Pin 3 / Pin 4, inputs with pull-down (read low
   * until the host drives them high). */
  GPIO_InitStruct.Pin = APEX_GPIO_PIN3_PIN | APEX_GPIO_PIN4_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* PC6 (CN10-19) — UART swap strap, pull-up; a jumper to CN10-20 (GND)
   * reads low. */
  GPIO_InitStruct.Pin = APEX_SWAP_STRAP_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(APEX_SWAP_STRAP_GPIO_PORT, &GPIO_InitStruct);

  /* B1 (PC13) — input, rising-edge interrupt (board has an external
   * pull-down; pressed = high). */
  GPIO_InitStruct.Pin = APEX_BUTTON_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(APEX_BUTTON_GPIO_PORT, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI13_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI13_IRQn);
}

/* The App layer hooks a button *press* as HAL_GPIO_EXTI_Falling_Callback
 * (the G0 Nucleo-64 button is active-low). On this board a press is the
 * rising edge, so route it to the same hook and keep the App unchanged. */
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == APEX_BUTTON_GPIO_PIN) {
    HAL_GPIO_EXTI_Falling_Callback(GPIO_Pin);
  }
}
