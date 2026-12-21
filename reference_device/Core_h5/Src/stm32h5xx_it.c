/* stm32h5xx_it.c — interrupt service routines (NUCLEO-H533RE).
 *
 * The M33 core adds SecureFault to the M4's fault set; the peripheral vectors
 * match usart.c/dma.c/gpio.c (per-channel GPDMA, EXTI13 for PC13).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"
#include "stm32h5xx_it.h"

#include "gpio.h"
#include "usart.h"

/* ---- Cortex-M33 core handlers ---- */

/* Double-ECC errors on a flash read raise NMI. The flight log reads its own
 * flash, where a power cut mid-write can leave such a quad-word: count it
 * and return, so the reader (dev_flog.c) can skip it. Any other NMI hangs. */
volatile uint32_t g_flash_eccd;

void NMI_Handler(void)
{
  if (__HAL_FLASH_GET_FLAG(FLASH_FLAG_ECCD)) {
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ECCD);
    g_flash_eccd++;
    return;
  }
  while (1) {
  }
}

void HardFault_Handler(void)
{
  while (1) {
  }
}

void MemManage_Handler(void)
{
  while (1) {
  }
}

void BusFault_Handler(void)
{
  while (1) {
  }
}

void UsageFault_Handler(void)
{
  while (1) {
  }
}

void SecureFault_Handler(void)
{
  while (1) {
  }
}

void SVC_Handler(void) {}

void DebugMon_Handler(void) {}

void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

/* ---- Peripheral handlers ---- */

void GPDMA1_Channel0_IRQHandler(void) /* USART1 RX (APEX) */
{
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
}

void GPDMA1_Channel1_IRQHandler(void) /* USART2 RX (VCP) */
{
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart1);
}

void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

void EXTI13_IRQHandler(void) /* B1 user button on PC13 */
{
  HAL_GPIO_EXTI_IRQHandler(APEX_BUTTON_GPIO_PIN);
}
