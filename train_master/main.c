/*
  main.c - "Hello World" application for JLX240160 on STM32G031 (train_master)
           with Software 4-wire SPI and 1 kHz Heartbeat on PA5 via SysTick Handler
*/

#include "stm32g0xx.h"
#include "delay.h"
#include "sys_util.h"
#include "u8g2.h"
#include "u8x8cb.h"

u8g2_t u8g2;
volatile unsigned long SysTickCount = 0;

void __attribute__ ((interrupt, used)) SysTick_Handler(void)
{
  SysTickCount++;  
  GPIOA->ODR ^= (1U << 5);
}

int main(void)
{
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

  u8g2_Setup_st75256_jlx240160_2(&u8g2, U8G2_R0, u8x8_byte_4wire_sw_spi, u8x8_gpio_and_delay_stm32g0);
  u8g2_InitDisplay(&u8g2);
  u8g2_SetPowerSave(&u8g2, 0);

  for (;;)
  {
    u8g2_FirstPage(&u8g2);
    do {
      /* Decorative outer double frame */
      u8g2_DrawFrame(&u8g2, 0, 0, 240, 160);
      u8g2_DrawFrame(&u8g2, 2, 2, 236, 156);

      /* Main greeting */
      u8g2_SetFont(&u8g2, u8g2_font_helvB14_tr);
      u8g2_DrawStr(&u8g2, 50, 45, "Hello World!");

      /* Hardware info */
      u8g2_SetFont(&u8g2, u8g2_font_helvB10_tr);
      u8g2_DrawStr(&u8g2, 35, 75, "STM32G031 Train Master");

      u8g2_SetFont(&u8g2, u8g2_font_6x12_tr);
      u8g2_DrawStr(&u8g2, 25, 105, "Display: JLX240160 (ST75256)");
      u8g2_DrawStr(&u8g2, 25, 120, "Interface: SW SPI (4-wire)");
      u8g2_DrawStr(&u8g2, 25, 135, "Heartbeat: PA5 @ 1 kHz");

    } while (u8g2_NextPage(&u8g2));

    delay_micro_seconds(100000UL);
  }
}
