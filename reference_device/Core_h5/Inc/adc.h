/* adc.h — ADC1 on PB1 (ADC12_INP5; Arduino A2 = ST morpho CN7 pin 32 on the
 * NUCLEO-H533RE): the APEX connector Pin-1 motor-current analog input.
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

extern ADC_HandleTypeDef hadc1;

void MX_ADC1_Init(void);

/* True once the ADC initialised + calibrated OK. */
bool adc_ready(void);

/* One-shot polled read of PB1, converted to millivolts (0..3300). Returns
 * false if the ADC isn't ready or the conversion times out. */
bool adc_read_mv(uint16_t *mv_out);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */
