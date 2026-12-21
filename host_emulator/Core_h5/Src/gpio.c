/*
 * gpio.c — GPIO bring-up for the APEX host emulator (NUCLEO-H533RE).
 *
 *   PC13  — B1 user button (ACTIVE-HIGH on this board; rising-edge EXTI13)
 *   PB3   — APEX connector Pin 3 drive (push-pull output, Arduino D3)
 *   PB5   — APEX connector Pin 4 drive (push-pull output, Arduino D4)
 *   PB14/PB15 — USART1 (APEX UART, Arduino D1/D0; configured in usart.c)
 *   PA2/PA3   — USART2 (ST-Link VCP REPL; configured in usart.c)
 *   PA5   — DAC1_OUT2, motor-current line, Arduino D13 (configured in dac.c;
 *           LD2 on the same pin glows with the level)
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

  /* PB3 / PB5 — connector Pin 3 / Pin 4 drive lines, idle low. */
  HAL_GPIO_WritePin(APEX_GPIO_PIN3_PORT, APEX_GPIO_PIN3_PIN, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(APEX_GPIO_PIN4_PORT, APEX_GPIO_PIN4_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = APEX_GPIO_PIN3_PIN | APEX_GPIO_PIN4_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(APEX_GPIO_PIN3_PORT, &GPIO_InitStruct);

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
 * (the G0/G4 Nucleo-64 buttons are active-low). On this board a press is the
 * rising edge, so route it to the same hook and keep the App unchanged. */
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == APEX_BUTTON_GPIO_PIN) {
    HAL_GPIO_EXTI_Falling_Callback(GPIO_Pin);
  }
}
