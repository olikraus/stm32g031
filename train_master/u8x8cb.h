/*
  u8x8cb.h - Hardware SPI and GPIO Callbacks for STM32G031 / JLX240160
*/

#ifndef _U8X8CB_H
#define _U8X8CB_H

#include <stdint.h>
#include "u8g2.h"

uint8_t u8x8_gpio_and_delay_stm32g0(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);
uint8_t u8x8_byte_stm32g0_hw_spi(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

#endif
