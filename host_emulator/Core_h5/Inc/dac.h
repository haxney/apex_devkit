/* dac.h — DAC1_OUT2 (PA5, Arduino D13 / morpho CN10 pin 11): the APEX
 * connector Pin-1 motor-current analog line. DAC1_OUT1 (PA4) is not on any
 * header of the NUCLEO-H533RE (UM3121 Table 17), so channel 2 is used.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __DAC_H__
#define __DAC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern DAC_HandleTypeDef hdac1;

/* DAC channel that drives the motor-current line (DAC1_OUT2 = PA5). */
#define APEX_AOUT_DAC_CHANNEL DAC_CHANNEL_2
#define APEX_AOUT_PIN_NAME    "DAC1_OUT2 PA5/D13"

void MX_DAC1_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __DAC_H__ */
