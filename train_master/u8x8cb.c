/*
  u8x8cb.c - Software 4-wire SPI and GPIO Callbacks for STM32G031 driving ST75256 JLX240160

  Pin mapping:
    PA0: LCD_DC   (Data/Command select)
    PA1: LCD_MOSI (Data / SDA)
    PA2: LCD_SCK  (Clock / SCK)
    PA3: LCD_CS   (Chip Select, active low)
*/

#include "stm32g0xx.h"
#include "delay.h"
#include "u8x8cb.h"

uint8_t u8x8_gpio_and_delay_stm32g0(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
  switch(msg)
  {
    case U8X8_MSG_GPIO_AND_DELAY_INIT:
      /* Enable GPIOA clock */
      RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
      __NOP();
      __NOP();

      /* Setup PA0 (DC), PA1 (MOSI/Data), PA2 (SCK/Clock), PA3 (CS) as high-speed push-pull outputs */
      GPIOA->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE1 | GPIO_MODER_MODE2 | GPIO_MODER_MODE3);
      GPIOA->MODER |= (GPIO_MODER_MODE0_0 | GPIO_MODER_MODE1_0 | GPIO_MODER_MODE2_0 | GPIO_MODER_MODE3_0);
      GPIOA->OTYPER &= ~(GPIO_OTYPER_OT0 | GPIO_OTYPER_OT1 | GPIO_OTYPER_OT2 | GPIO_OTYPER_OT3);
      GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED0 | GPIO_OSPEEDR_OSPEED1 | GPIO_OSPEEDR_OSPEED2 | GPIO_OSPEEDR_OSPEED3);
      GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD0 | GPIO_PUPDR_PUPD1 | GPIO_PUPDR_PUPD2 | GPIO_PUPDR_PUPD3);
      
      /* De-assert CS (high) and set DC high */
      GPIOA->BSRR = GPIO_BSRR_BS0 | GPIO_BSRR_BS3;
      break;

    case U8X8_MSG_DELAY_NANO:
      break;

    case U8X8_MSG_DELAY_100NANO:
      delay_micro_seconds((arg_int + 9) / 10);
      break;

    case U8X8_MSG_DELAY_10MICRO:
      delay_micro_seconds(arg_int * 10UL);
      break;

    case U8X8_MSG_DELAY_MILLI:
      delay_micro_seconds(arg_int * 1000UL);
      break;

    case U8X8_MSG_GPIO_CS:
      if (arg_int == 0)
        GPIOA->BSRR = GPIO_BSRR_BR3;  /* Active low: clear PA3 */
      else
        GPIOA->BSRR = GPIO_BSRR_BS3;  /* Inactive: set PA3 */
      break;

    case U8X8_MSG_GPIO_DC:
      if (arg_int == 0)
        GPIOA->BSRR = GPIO_BSRR_BR0;  /* Command mode: clear PA0 */
      else
        GPIOA->BSRR = GPIO_BSRR_BS0;  /* Data mode: set PA0 */
      break;

    case U8X8_MSG_GPIO_RESET:
      /* RES is tied to +3.3V externally, acknowledge reset message */
      break;

    case U8X8_MSG_GPIO_SPI_CLOCK:
      if (arg_int == 0)
        GPIOA->BSRR = GPIO_BSRR_BR2;  /* Clock low: clear PA2 */
      else
        GPIOA->BSRR = GPIO_BSRR_BS2;  /* Clock high: set PA2 */
      break;

    case U8X8_MSG_GPIO_SPI_DATA:
      if (arg_int == 0)
        GPIOA->BSRR = GPIO_BSRR_BR1;  /* Data low: clear PA1 */
      else
        GPIOA->BSRR = GPIO_BSRR_BS1;  /* Data high: set PA1 */
      break;

    default:
      u8x8_SetGPIOResult(u8x8, 1);
      break;
  }
  return 1;
}
