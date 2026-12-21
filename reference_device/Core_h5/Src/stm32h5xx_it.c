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

/* HardFault: print where it happened on the VCP (USART2, polled), then hang.
 * The debug probe can't attach from every PC, so this is often the only way
 * to see a fault. MemManage/BusFault/UsageFault are not enabled and escalate
 * here. */
static void fault_puts(const char *s)
{
  while (*s) {
    while ((USART2->ISR & USART_ISR_TXE_TXFNF) == 0u) {
    }
    USART2->TDR = (uint8_t)*s++;
  }
}

static void fault_hex(const char *name, uint32_t v)
{
  char b[11] = "0x00000000";
  for (int i = 0; i < 8; i++) {
    b[9 - i] = "0123456789abcdef"[v & 15u];
    v >>= 4;
  }
  fault_puts(name);
  fault_puts(b);
}

__attribute__((used)) void fault_dump(const uint32_t *frame, uint32_t exc_return)
{
  fault_puts("\r\n*** HARDFAULT");
  fault_hex(" pc=", frame[6]);
  fault_hex(" lr=", frame[5]);
  fault_hex(" cfsr=", SCB->CFSR);
  fault_hex(" hfsr=", SCB->HFSR);
  fault_hex(" bfar=", SCB->BFAR);
  fault_hex(" mmfar=", SCB->MMFAR);
  fault_hex(" exc_ret=", exc_return);
  fault_puts("\r\n");
  while (1) {
  }
}

__attribute__((naked)) void HardFault_Handler(void)
{
  __asm volatile(
      "tst lr, #4\n"
      "ite eq\n"
      "mrseq r0, msp\n"
      "mrsne r0, psp\n"
      "mov r1, lr\n"
      "b fault_dump\n");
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
