/*
 * main.c — APEX host emulator entry point (NUCLEO-H533RE / STM32H5).
 *
 * Brings up the H5 (clocks, peripherals) then hands off to the shared APEX host
 * application in apex_host_app.c — byte-for-byte the same App/ layer the G071
 * and G491 builds use; only this Core BSP differs (M33 clock tree, hard-float,
 * GPDMA linked-list RX rings, per-line EXTI vectors).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "main.h"

#include "dac.h"
#include "dma.h"
#include "gpio.h"
#include "usart.h"

#include "apex_host_app.h"

void SystemClock_Config(void);

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  /* Instruction cache in front of the flash: on the H5 this is what keeps
   * fetches at full speed with 5 wait states. */
  if (HAL_ICACHE_Enable() != HAL_OK) {
    Error_Handler();
  }

  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init(); /* APEX link to the device under test */
  MX_USART2_UART_Init(); /* ST-Link VCP — REPL + log */
  MX_DAC1_Init();        /* motor-current analog line (PA5 / Arduino D13) */

  apex_host_app_init();

  while (1)
  {
    apex_host_app_tick();
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /* 240 MHz needs voltage scale 0 (the H533's top range, good to 250 MHz). */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE0) != HAL_OK) {
    Error_Handler();
  }

  /* PLL1 from the 64 MHz HSI, no HSE dependency (Nucleo HSE bridges left as
   * shipped):
   *   64 MHz /M(4) = 16 MHz  ->  xN(30) = 480 MHz VCO  ->  /P(2) = 240 MHz SYSCLK
   * 16 MHz PLL input is VCI range 3 (8-16 MHz); 480 MHz is in the wide VCO
   * range (192-836 MHz). */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLL1_SOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 30;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1_VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1_VCORANGE_WIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                                RCC_CLOCKTYPE_PCLK3;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_HCLK_DIV1;
  /* 240 MHz at VOS0 -> 5 flash wait states (RM0481 Table 29). */
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
    Error_Handler();
  }

  /* Flash programming delay for HCLK > 168 MHz (only matters for flash
   * writes, which this firmware never does, but keep ACR consistent). */
  __HAL_FLASH_SET_PROGRAM_DELAY(FLASH_PROGRAMMING_DELAY_2);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
