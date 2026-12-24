/*
  main.c - Application with KY-040 Encoder & Pushbutton for JLX240160 on STM32G031 (train_master)
           with Hardware SPI @ 16 MHz and 1 kHz Heartbeat on PA5 via SysTick Handler
*/

#include "stm32g0xx.h"
#include "delay.h"
#include "sys_util.h"
#include "u8g2.h"
#include "u8x8cb.h"
#include "encoder.h"

u8g2_t u8g2;
volatile unsigned long SysTickCount = 0;

void __attribute__ ((interrupt, used)) SysTick_Handler(void)
{
  SysTickCount++;  
  GPIOA->ODR ^= (1U << 5);
  encoder_poll();
}

void format_int32(int32_t val, char *buf)
{
  uint8_t idx = 0;
  if (val < 0)
  {
    buf[idx++] = '-';
    val = -val;
  }
  else
  {
    buf[idx++] = ' ';
  }
  
  char temp[12];
  uint8_t t_idx = 0;
  if (val == 0)
  {
    temp[t_idx++] = '0';
  }
  else
  {
    while (val > 0 && t_idx < 10)
    {
      temp[t_idx++] = '0' + (val % 10);
      val /= 10;
    }
  }
  while (t_idx > 0)
  {
    buf[idx++] = temp[--t_idx];
  }
  buf[idx] = '\0';
}

int main(void)
{
  uint32_t start_ms;
  uint32_t frame_cnt = 0;
  uint32_t fps = 0;

  char cnt_buf[16];
  uint8_t last_left = 0;
  uint8_t last_right = 0;
  uint8_t last_pressed = 0;

  set_64mhz_sysclk();

  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  __NOP();
  __NOP();

  GPIOA->MODER &= ~GPIO_MODER_MODE5;
  GPIOA->MODER |= GPIO_MODER_MODE5_0;
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT5;
  GPIOA->OSPEEDR |= GPIO_OSPEEDR_OSPEED5;
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD5;

  SysTick->LOAD = (SystemCoreClock / 2000UL) - 1;
  SysTick->VAL = 0;
  SysTick->CTRL = 7;

  delay_micro_seconds(20000UL);

  encoder_init();

  u8g2_Setup_st75256_jlx240160_f(&u8g2, U8G2_R0, u8x8_byte_stm32g0_hw_spi, u8x8_gpio_and_delay_stm32g0);
  u8g2_InitDisplay(&u8g2);
  u8g2_SetPowerSave(&u8g2, 0);

  start_ms = SysTickCount;

  for (;;)
  {
    if (rotenc_left) { last_left = 1; rotenc_left = 0; }
    if (rotenc_right) { last_right = 1; rotenc_right = 0; }
    if (rotenc_button_is_pressed) { last_pressed = 1; rotenc_button_is_pressed = 0; }

    u8g2_FirstPage(&u8g2);
    do {
      u8g2_DrawFrame(&u8g2, 0, 0, 240, 160);
      u8g2_DrawFrame(&u8g2, 2, 2, 236, 156);

      u8g2_SetFont(&u8g2, u8g2_font_helvB14_tr);
      u8g2_DrawStr(&u8g2, 45, 30, "Train Master");

      format_int32(rotenc_counter, cnt_buf);
      u8g2_SetFont(&u8g2, u8g2_font_helvB10_tr);
      u8g2_DrawStr(&u8g2, 25, 60, "Counter:");
      u8g2_DrawStr(&u8g2, 110, 60, cnt_buf);

      u8g2_DrawStr(&u8g2, 25, 80, "Button:");
      u8g2_DrawStr(&u8g2, 110, 80, rotenc_button_state ? "PRESSED " : "RELEASED");

      u8g2_DrawStr(&u8g2, 25, 100, "Action:");
      char act_buf[32] = "";
      uint8_t a_idx = 0;
      if (last_left)  { act_buf[a_idx++] = 'L'; act_buf[a_idx++] = '<'; }
      if (last_right) { act_buf[a_idx++] = 'R'; act_buf[a_idx++] = '>'; }
      if (last_pressed) { act_buf[a_idx++] = 'P'; act_buf[a_idx++] = '!'; }
      act_buf[a_idx] = '\0';
      u8g2_DrawStr(&u8g2, 110, 100, act_buf);

      u8g2_SetFont(&u8g2, u8g2_font_6x12_tr);
      u8g2_DrawStr(&u8g2, 25, 125, "Display: JLX240160 (ST75256)");
      u8g2_DrawStr(&u8g2, 25, 140, "FPS:");
      u8g2_DrawStr(&u8g2, 55, 140, u8x8_u16toa(fps, 3));
      u8g2_DrawStr(&u8g2, 120, 140, "HB: PA5 @ 1kHz");

    } while (u8g2_NextPage(&u8g2));

    last_left = 0;
    last_right = 0;
    last_pressed = 0;

    frame_cnt++;

    if (SysTickCount - start_ms >= 1000)
    {
      fps = frame_cnt;
      frame_cnt = 0;
      start_ms = SysTickCount;
    }
  }
}
