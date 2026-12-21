/*
 * dac.c — DAC1 channel 2 (DAC1_OUT2 = PA5, Arduino D13 / ST morpho CN10
 * pin 11) emulating the APEX connector Pin-1 motor-current analog line.
 * DAC1_OUT1 (PA4, the pin the G071/G491 builds use) is not routed to any
 * header on the NUCLEO-H533RE (UM3121 Table 17), so this board uses the other
 * channel. PA5 also drives LD2 through a transistor, so the LED glows with the
 * motor-current level (remove SB6 to disconnect it). Software-driven, output
 * buffer on. The high-frequency interface mode is left automatic so the DAC's bus
 * timing follows the 240 MHz AHB.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#include "dac.h"

DAC_HandleTypeDef hdac1;

void MX_DAC1_Init(void)
{
  DAC_ChannelConfTypeDef sConfig = {0};

  hdac1.Instance = DAC1;
  if (HAL_DAC_Init(&hdac1) != HAL_OK) {
    Error_Handler();
  }

  sConfig.DAC_HighFrequency = DAC_HIGH_FREQUENCY_INTERFACE_MODE_AUTOMATIC;
  sConfig.DAC_DMADoubleDataMode = DISABLE;
  sConfig.DAC_SignedFormat = DISABLE;
  sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL; /* pin only */
  sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
  if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, APEX_AOUT_DAC_CHANNEL) != HAL_OK) {
    Error_Handler();
  }
}

void HAL_DAC_MspInit(DAC_HandleTypeDef *dacHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if (dacHandle->Instance == DAC1) {
    __HAL_RCC_DAC1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA5 ------> DAC1_OUT2 */
    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}

void HAL_DAC_MspDeInit(DAC_HandleTypeDef *dacHandle)
{
  if (dacHandle->Instance == DAC1) {
    __HAL_RCC_DAC1_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5);
  }
}
