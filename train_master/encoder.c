/*
  encoder.c - Software Quadrature Encoder & Pushbutton Driver for STM32G031

  Pin mapping:
    PA8: ENC_A (CLK)
    PA7: ENC_B (DT)
    PA6: ENC_SW (Pushbutton, active low)
*/

#include "stm32g0xx.h"
#include "encoder.h"

volatile uint8_t rotenc_left = 0;
volatile uint8_t rotenc_right = 0;
volatile uint8_t rotenc_button_state = 0;
volatile uint8_t rotenc_button_is_short = 0;
volatile uint8_t rotenc_button_is_long = 0;
volatile int32_t rotenc_counter = 0;

static uint8_t last_clk_state = 1;
static uint8_t button_debounce_cnt = 0;
static uint32_t press_duration_ms = 0;
static uint16_t boot_stabilize_cnt = 300; /* Ignore button for first 300ms after boot */

void encoder_init(void)
{
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  __NOP();
  __NOP();

  /* Configure PA8 (CLK) and PA7 (DT) as inputs with pull-up */
  GPIOA->MODER &= ~((3U << (8 * 2)) | (3U << (7 * 2)));
  GPIOA->PUPDR &= ~((3U << (8 * 2)) | (3U << (7 * 2)));
  GPIOA->PUPDR |=  ((1U << (8 * 2)) | (1U << (7 * 2)));

  /* Configure PA6 (SW) as input with pull-up */
  GPIOA->MODER &= ~(3U << (6 * 2));
  GPIOA->PUPDR &= ~(3U << (6 * 2));
  GPIOA->PUPDR |=  (1U << (6 * 2));

  last_clk_state = (GPIOA->IDR & (1U << 8)) ? 1 : 0;
  boot_stabilize_cnt = 300;
}

void encoder_poll(void)
{
  /* 1. Software Quadrature Decoding (CLK on PA8, DT on PA7) */
  uint8_t clk_state = (GPIOA->IDR & (1U << 8)) ? 1 : 0;
  uint8_t dt_state  = (GPIOA->IDR & (1U << 7)) ? 1 : 0;

  if (last_clk_state == 1 && clk_state == 0) /* Falling edge on CLK */
  {
    if (dt_state == 1)
    {
      rotenc_left = 1;
      rotenc_counter--;
    }
    else
    {
      rotenc_right = 1;
      rotenc_counter++;
    }
  }
  last_clk_state = clk_state;

  /* 2. Boot stabilization guard */
  if (boot_stabilize_cnt > 0)
  {
    boot_stabilize_cnt--;
    rotenc_button_is_short = 0;
    rotenc_button_is_long = 0;
    return;
  }

  /* 3. Pushbutton Polling & Release-Triggered Short/Long Press Detection (SW on PA6, active low) */
  uint8_t pin_pressed = ((GPIOA->IDR & (1U << 6)) == 0) ? 1 : 0;
  
  if (pin_pressed)
  {
    if (button_debounce_cnt < 5)
      button_debounce_cnt++;
  }
  else
  {
    if (button_debounce_cnt > 0)
      button_debounce_cnt--;
  }

  uint8_t prev_state = rotenc_button_state;
  if (button_debounce_cnt >= 3)
  {
    rotenc_button_state = 1;
    if (prev_state == 0)
    {
      press_duration_ms = 0;
    }
    else
    {
      press_duration_ms++;
    }
  }
  else if (button_debounce_cnt <= 1)
  {
    if (prev_state == 1)
    {
      if (press_duration_ms >= 2000)
      {
        rotenc_button_is_long = 1;
      }
      else if (press_duration_ms > 30)
      {
        rotenc_button_is_short = 1;
      }
      press_duration_ms = 0;
    }
    rotenc_button_state = 0;
  }
}
