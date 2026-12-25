/*
  u8x8cb.c - Hardware SPI and GPIO Callbacks for STM32G031 driving ST75256 JLX240160

  Pin mapping (with swapped A1/A2 for STM32G031 SPI1 hardware pinout):
    PA0: LCD_DC   (Data/Command select)
    PA1: LCD_SCK  (SPI1_SCK, AF0)
    PA2: LCD_MOSI (SPI1_MOSI, AF0)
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

      /* Setup PA0 (DC) and PA3 (CS) as high-speed push-pull outputs */
      GPIOA->MODER &= ~(GPIO_MODER_MODE0 | GPIO_MODER_MODE3);
      GPIOA->MODER |= (GPIO_MODER_MODE0_0 | GPIO_MODER_MODE3_0);
      GPIOA->OTYPER &= ~(GPIO_OTYPER_OT0 | GPIO_OTYPER_OT3);
      GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED0 | GPIO_OSPEEDR_OSPEED3);
      GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD0 | GPIO_PUPDR_PUPD3);
      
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
      break;

    default:
      u8x8_SetGPIOResult(u8x8, 1);
      break;
  }
  return 1;
}

uint8_t u8x8_byte_stm32g0_hw_spi(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr)
{
  uint8_t *data;
  switch(msg)
  {
    case U8X8_MSG_BYTE_SEND:
      data = (uint8_t *)arg_ptr;
      while(arg_int > 0)
      {
        while (!(SPI1->SR & SPI_SR_TXE))
          ;
        *(__IO uint8_t *)&(SPI1->DR) = *data;
        data++;
        arg_int--;
      }
      break;

    case U8X8_MSG_BYTE_INIT:
      /* Enable GPIOA and SPI1 clocks */
      RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
      RCC->APBENR2 |= RCC_APBENR2_SPI1EN;
      __NOP();
      __NOP();

      /* Setup PA1 (SCK) and PA2 (MOSI) in AF0 for SPI1 */
      GPIOA->MODER &= ~(GPIO_MODER_MODE1 | GPIO_MODER_MODE2);
      GPIOA->MODER |= (GPIO_MODER_MODE1_1 | GPIO_MODER_MODE2_1); /* Alternate function */
      GPIOA->AFR[0] &= ~(GPIO_AFRL_AFSEL1 | GPIO_AFRL_AFSEL2);   /* AF0 = SPI1 */
      GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED1 | GPIO_OSPEEDR_OSPEED2); /* High speed */
      GPIOA->OTYPER &= ~(GPIO_OTYPER_OT1 | GPIO_OTYPER_OT2);     /* Push-pull */
      GPIOA->PUPDR &= ~(GPIO_PUPDR_PUPD1 | GPIO_PUPDR_PUPD2);    /* No pull */

      /* Configure SPI1: Master mode, SSM/SSI=1 */
      /* 16 MHz at 64 MHz SYSCLK (BR /4 prescaler): SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_0; */
      /* 32 MHz at 64 MHz SYSCLK (BR /2 prescaler): SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI; */
      SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_0;
      SPI1->CR2 = SPI_CR2_FRXTH | SPI_CR2_DS_0 | SPI_CR2_DS_1 | SPI_CR2_DS_2;
      SPI1->CR1 |= SPI_CR1_SPE;

      u8x8_gpio_SetCS(u8x8, u8x8->display_info->chip_disable_level);
      break;

    case U8X8_MSG_BYTE_SET_DC:
      while (SPI1->SR & SPI_SR_BSY)
        ;
      u8x8_gpio_SetDC(u8x8, arg_int);
      break;

    case U8X8_MSG_BYTE_START_TRANSFER:
      u8x8_gpio_SetCS(u8x8, u8x8->display_info->chip_enable_level);
      u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_DELAY_NANO, u8x8->display_info->post_chip_enable_wait_ns, NULL);
      break;

    case U8X8_MSG_BYTE_END_TRANSFER:
      while (SPI1->SR & SPI_SR_BSY)
        ;
      u8x8->gpio_and_delay_cb(u8x8, U8X8_MSG_DELAY_NANO, u8x8->display_info->pre_chip_disable_wait_ns, NULL);
      u8x8_gpio_SetCS(u8x8, u8x8->display_info->chip_disable_level);
      break;

    default:
      return 0;
  }
  return 1;
}
