/*
  encoder.c - KY-040 Rotary Encoder and Pushbutton Driver for STM32G031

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
volatile uint8_t rotenc_button_is_pressed = 0;
volatile int32_t rotenc_counter = 0;

static uint8_t last_clk_state = 1;
static uint8_t button_debounce_cnt = 0;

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
}

void encoder_poll(void)
{
  uint8_t clk_state = (GPIOA->IDR & (1U << 8)) ? 1 : 0;
  uint8_t dt_state  = (GPIOA->IDR & (1U << 7)) ? 1 : 0;

  if (last_clk_state == 1 && clk_state == 0)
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
      rotenc_button_is_pressed = 1;
    }
  }
  else if (button_debounce_cnt <= 1)
  {
    rotenc_button_state = 0;
  }
}
