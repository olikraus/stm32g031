/*
  encoder.h - KY-040 Rotary Encoder and Pushbutton Driver for STM32G031
*/

#ifndef _ENCODER_H
#define _ENCODER_H

#include <stdint.h>

extern volatile uint8_t rotenc_left;
extern volatile uint8_t rotenc_right;
extern volatile uint8_t rotenc_button_state;
extern volatile uint8_t rotenc_button_is_pressed;
extern volatile int32_t rotenc_counter;

void encoder_init(void);
void encoder_poll(void);

#endif
