/*
 * adc.c — ADC1 channel 5 (PB1: Arduino A2 and morpho CN7 pin 32 on the
 * NUCLEO-H533RE, per UM3121 Tables 16-17): the APEX connector Pin-1
 * motor-current line. PA4 is not on any header of this board.
 * Polled, 12-bit, kernel clock HSI/4. If init fails the
 * device still runs and adc_read_mv() returns false.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "adc.h"

ADC_HandleTypeDef hadc1;
static bool s_adc_ok;

void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.SamplingMode = ADC_SAMPLING_MODE_NORMAL;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) {
    return; /* leave s_adc_ok false; device still runs */
  }

  sConfig.Channel = ADC_CHANNEL_5; /* PB1 = ADC12_INP5 */
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
    return;
  }

  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) {
    return;
  }
  s_adc_ok = true;
}

void HAL_ADC_MspInit(ADC_HandleTypeDef *adcHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  if (adcHandle->Instance == ADC1) {
    /* ADC/DAC kernel clock from the HSI (64 MHz), independent of HCLK. */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADCDAC;
    PeriphClkInit.AdcDacClockSelection = RCC_ADCDACCLKSOURCE_HSI;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
      return; /* no kernel clock: calibration times out and the ADC stays off */
    }
    __HAL_RCC_ADC_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB1 ------> ADC1_INP5 */
    GPIO_InitStruct.Pin = GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
}

bool adc_ready(void)
{
  return s_adc_ok;
}

bool adc_read_mv(uint16_t *mv_out)
{
  if (!s_adc_ok) return false;
  if (HAL_ADC_Start(&hadc1) != HAL_OK) return false;
  bool ok = (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK);
  uint32_t raw = ok ? HAL_ADC_GetValue(&hadc1) : 0;
  HAL_ADC_Stop(&hadc1);
  if (!ok) return false;
  /* 12-bit, Vref = 3.3 V. */
  if (mv_out) *mv_out = (uint16_t)(raw * 3300u / 4095u);
  return true;
}
