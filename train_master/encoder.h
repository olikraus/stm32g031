/*
  encoder.h - Software Quadrature Encoder & Pushbutton (Short/Long Press) Driver for STM32G031
*/

#ifndef _ENCODER_H
#define _ENCODER_H

#include <stdint.h>

extern volatile uint8_t rotenc_left;
extern volatile uint8_t rotenc_right;
extern volatile uint8_t rotenc_button_state;
extern volatile uint8_t rotenc_button_is_short;
extern volatile uint8_t rotenc_button_is_long;
extern volatile int32_t rotenc_counter;

void encoder_init(void);
void encoder_poll(void);

#endif
