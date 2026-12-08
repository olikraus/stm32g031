/* 

  U8g2 test with the STM32G031

  Copyright (c) 2021, olikraus@gmail.com
  All rights reserved.

  Redistribution and use in source and binary forms, with or without
  modification, are permitted provided that the following conditions are met:

  1. Redistributions of source code must retain the above copyright notice, this
     list of conditions and the following disclaimer.

  2. Redistributions in binary form must reproduce the above copyright notice,
     this list of conditions and the following disclaimer in the documentation
     and/or other materials provided with the distribution.

  3. Neither the name of the copyright holder nor the names of its
     contributors may be used to endorse or promote products derived from
     this software without specific prior written permission.

  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
  DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
  FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
  DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
  SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.  


  Default clock is HSI16 (16 MHz)
    
  Ensure that -DUSER_VECT_TAB_ADDRESS is set during compilation, otherwise
  interrupts will not work after the "go" commant of the flashware USART upload.
  
  Problem is, that SCB->VTOR doesn't point to FLASH_BASE, so manually
  assigning SCB->VTOR = FLASH_BASE;	will also fix this.

  If -DUSER_VECT_TAB_ADDRESS is defined, then the SCB->VTOR is set in
  SystemInit(void) which is called by the reset handler (.s file).

  Hardware / Pin Connections:

  OLED Display (I2C):
    SCL: PA2 (ADC1_IN2 / I2C1_SCL)
    SDA: PA1 (ADC1_IN1 / I2C1_SDA)

  Varpot (Speed / Direction):
    PA0 (ADC1_IN0)

  DRV8876 Motor Controller:
    VM:    12V Motor Power Supply
    GND:   Common Ground
    VREF:  Can be open (connected to nSLEEP via 10k resistor)
    POE:   PA5 (PMODE, Low = PH/EN mode)
    SEP:   PA4 (nSLEEP, High = Wake driver)
    PH:    PA6 (Direction / Phase GPIO output)
    EN:    PA7 (TIM3_CH2, PWM Speed Control)
    FUT:   PA8 (nFAULT, input with internal pull-up)
    CS:    Not used / Open

  The code will read the varpot (12 bit) and control motor speed/direction via DRV8876.

*/

#include "stm32g0xx.h"
#include "delay.h"
#include "sys_util.h"
#include "adc.h"
#include "u8g2.h"

uint8_t u8x8_gpio_and_delay_stm32g0(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);

/*===========================================*/

/*
  TIM3: PWM generation for DRV8876 (PH/EN mode)
  - EN:  PA7 (TIM3_CH2, PWM speed control)
  - PH:  PA6 (Direction / Phase GPIO output)
  - SEP: PA4 (nSLEEP GPIO output, High to wake driver)
  - POE: PA5 (PMODE GPIO output, Low to select PH/EN mode)
  - FUT: PA8 (nFAULT GPIO input with pull-up)
*/

#define TIM3_BIT_CNT 11
#define TIM3_ARR ((1<<(TIM3_BIT_CNT))-1)

void tim3_init(uint16_t hz)
{
  uint16_t prescaler = (SystemCoreClock >> TIM3_BIT_CNT)/(uint32_t)hz;
  if ( prescaler == 0 )
    prescaler = 1;

  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;		/* Enable clock for GPIO Port A */
  RCC->APBENR1 |= RCC_APBENR1_TIM3EN;		/* Enable clock for TIM3 */
  __NOP();
  __NOP();

  /*=== PA4: SEP (nSLEEP) -> Output, High to wake DRV8876 ===*/
  GPIOA->MODER &= ~GPIO_MODER_MODE4;
  GPIOA->MODER |= GPIO_MODER_MODE4_0;		/* Output mode */
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT4;		/* Push-Pull */
  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED4;	/* Low speed */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD4;		/* No pullup/pulldown */
  GPIOA->BSRR = GPIO_BSRR_BS4;			/* Wake DRV8876 */

  /*=== PA5: POE (PMODE) -> Output, Low to select PH/EN mode ===*/
  GPIOA->MODER &= ~GPIO_MODER_MODE5;
  GPIOA->MODER |= GPIO_MODER_MODE5_0;		/* Output mode */
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT5;		/* Push-Pull */
  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED5;	/* Low speed */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD5;		/* No pullup/pulldown */
  GPIOA->BSRR = GPIO_BSRR_BR5;			/* PMODE = 0 (PH/EN mode) */

  /*=== PA6: PH (Direction / Phase) -> Output ===*/
  GPIOA->MODER &= ~GPIO_MODER_MODE6;
  GPIOA->MODER |= GPIO_MODER_MODE6_0;		/* Output mode */
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT6;		/* Push-Pull */
  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED6;	/* Low speed */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD6;		/* No pullup/pulldown */
  GPIOA->BSRR = GPIO_BSRR_BR6;			/* Initial direction: 0 */

  /*=== PA7: EN (PWM via TIM3_CH2) -> Alternate function AF1 ===*/
  GPIOA->MODER &= ~GPIO_MODER_MODE7;
  GPIOA->MODER |= GPIO_MODER_MODE7_1;		/* Alternate Function mode */
  GPIOA->AFR[0] &= ~(0xf << (7*4));
  GPIOA->AFR[0] |= (1 << (7*4));		/* AF1: TIM3_CH2 */
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT7;		/* Push-Pull */
  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED7;	/* Low speed */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD7;		/* No pullup/pulldown */

  /*=== PA8: FUT (nFAULT) -> Input with pull-up ===*/
  GPIOA->MODER &= ~GPIO_MODER_MODE8;		/* Input mode (00) */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD8;
  GPIOA->PUPDR |= GPIO_PUPDR_PUPD8_0;		/* Pull-up (01) */

  /*=== TIM3 PWM on Channel 2 ===*/
  TIM3->CR1 = 0;
  TIM3->CR2 = 0;
  TIM3->CCER = TIM_CCER_CC2E;			/* Enable Channel 2 output */
  TIM3->CCMR1 = (6 << TIM_CCMR1_OC2M_Pos)	/* PWM Mode 1 (output high if cnt < cmp) */
              | TIM_CCMR1_OC2PE;		/* Preload enable for CCR2 */
  TIM3->PSC = prescaler - 1;
  TIM3->ARR = TIM3_ARR;
  TIM3->CCR2 = 0;				/* Initial duty: 0 */
  TIM3->CR1 = TIM_CR1_ARPE			/* Auto-reload preload enable */
            | TIM_CR1_CEN;			/* Counter enable */
}

/*
  duty:
    0 .. (1<<TIM3_BIT_CNT)-1
*/
void tim3_set_duty(uint16_t duty, uint16_t is_backward)
{
  if ( duty > TIM3_ARR )
    duty = TIM3_ARR;
  TIM3->CCR2 = duty;

  if ( is_backward )
  {
    GPIOA->BSRR = GPIO_BSRR_BS6;		/* PH = 1 */
  }
  else
  {
    GPIOA->BSRR = GPIO_BSRR_BR6;		/* PH = 0 */
  }
}


/*===========================================*/

u8g2_t u8g2;
volatile unsigned long SysTickCount = 0;
volatile uint16_t tim3_duty = 0;


void __attribute__ ((interrupt, used)) SysTick_Handler(void)
{
  SysTickCount++;  
}

#define ADC_RAW_SAMPLE_CNT 2

uint16_t adc_raw_sample_array[ADC_RAW_SAMPLE_CNT+100] __attribute__ ((aligned (4)));


const char *U32ToHex(uint32_t value)
{
    static char hex[] = "0123456789ABCDEF";
    static char buffer[10];

    for (uint8_t i = 0; i < 8; i++)
    {
        buffer[i] = hex[(value >> (28 - 4 * i)) & 0x0F];
    }

    buffer[8] = 0;
    return buffer;
}

uint32_t acr = 0;
uint32_t test1 = 0;
uint32_t test2 = 0;
uint32_t before = 0;
uint32_t after = 0;
uint32_t debug_enabled = 0;

void drawDisplay(void)
{
  uint16_t refint = adc_get_value(13);  // bandgap reference 1212mV
  uint16_t supply = (4095UL*1212UL)/refint;


  u8g2_SetFont(&u8g2, u8g2_font_6x12_tf);
  u8g2_ClearBuffer(&u8g2);
  u8g2_DrawStr(&u8g2, 0,12, "STM32G031");
  u8g2_DrawStr(&u8g2, 70,12, u8x8_u8toa(SystemCoreClock/1000000, 2));
  u8g2_DrawStr(&u8g2, 85,12, "MHz");

  /*
  u8g2_DrawStr(&u8g2, 0,24, "APBENR1:");
  u8g2_DrawStr(&u8g2, 50,24, U32ToHex(RCC->APBENR1));

  u8g2_DrawStr(&u8g2, 0,36, "ACR:");
  u8g2_DrawStr(&u8g2, 50,36, U32ToHex(acr));
  */
  
  u8g2_DrawStr(&u8g2, 0,36, "Duty:");
  u8g2_DrawStr(&u8g2, 75,36, u8x8_u16toa(tim3_duty, 5));

  u8g2_DrawStr(&u8g2, 0,48, "PA0:");
  u8g2_DrawStr(&u8g2, 75,48, u8x8_u16toa(adc_get_value(0), 5));

  
  //u8g2_DrawStr(&u8g2, 0,36, "SysTick:");
  //u8g2_DrawStr(&u8g2, 75,36, u8x8_u16toa(SysTickCount, 5));


  u8g2_DrawStr(&u8g2, 0,60, "Supply (mV):");
  u8g2_DrawStr(&u8g2, 75,60, u8x8_u16toa(supply, 4));
  
  
  
  u8g2_SendBuffer(&u8g2);
}

void initDisplay(void)
{
  /* setup display */
  u8g2_Setup_ssd1306_i2c_128x64_noname_f(&u8g2, U8G2_R0, u8x8_byte_sw_i2c, u8x8_gpio_and_delay_stm32g0);
  u8g2_InitDisplay(&u8g2);
  u8g2_SetPowerSave(&u8g2, 0);
}



/* probably not required, but just in case... */
void SWD_Enable(void)
{
  RCC->APBENR1 |= RCC_APBENR1_DBGEN;
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  FLASH->ACR |= FLASH_ACR_DBG_SWEN;

  // PA13 und PA14: Alternate Function
  GPIOA->MODER &= ~((3UL << 26) | (3UL << 28));
  GPIOA->MODER |=  ((2UL << 26) | (2UL << 28));

  // Both Pins: AF0
  GPIOA->AFR[1] &= ~((15UL << 20) | (15UL << 24));

  // PA13 Pull-up, PA14 Pull-down
  GPIOA->PUPDR &= ~((3UL << 26) | (3UL << 28));
  GPIOA->PUPDR |=  ((1UL << 26) | (2UL << 28));
}

#define ADC_BIT_CNT 12
#define ADC_MAX ((1<<ADC_BIT_CNT)-1)
#define VAR_POT_ZERO_RANGE 10

void set_duty_by_var_pot(void)
{
    uint16_t adc = adc_get_value(0);  // 12 Bit
    uint32_t adc_zero_range = (ADC_MAX * VAR_POT_ZERO_RANGE) / 100;
    uint32_t low_bound = (ADC_MAX / 2) - (adc_zero_range / 2);
    uint32_t high_bound = (ADC_MAX / 2) + (adc_zero_range / 2);
    
    tim3_duty = 0;
    uint16_t inv = 0;

    if ( adc <= low_bound )
    {
      inv = 1;
      if ( low_bound > 0 )
      {
        tim3_duty = ((uint32_t)(low_bound - adc) * TIM3_ARR) / low_bound;
      }
      else
      {
        tim3_duty = TIM3_ARR;
      }
    }
    else if ( adc < high_bound )
    {
      inv = 0;
      tim3_duty = 0;
    }
    else
    {
      inv = 0;
      uint32_t span = ADC_MAX - high_bound;
      if ( span > 0 )
      {
        tim3_duty = ((uint32_t)(adc - high_bound) * TIM3_ARR) / span;
      }
      else
      {
        tim3_duty = TIM3_ARR;
      }
    }
      
    tim3_set_duty(tim3_duty, inv);
}

int main()
{
  
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;		/* Enable clock for GPIO Port A */
  __NOP();
  __NOP();

  
  set_64mhz_sysclk(); 
  //restore_swd_pa13_pa14();
  
  /*=== PA3: Analog Input (ADC1_IN3) ===*/
  GPIOA->MODER |= GPIO_MODER_MODE3;		/* Analog mode for PA3 (ADC1_IN3) */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD3;		/* No pullup/pulldown */
  
  SysTick->LOAD = 16000*500 - 1;        // Blink with 4 Hz 
  SysTick->VAL = 0;
  SysTick->CTRL = 7;   /* enable, generate interrupt (SysTick_Handler), do not divide by 2 */
  
  adc_init();
  initDisplay();
  tim3_init(150);


  SWD_Enable();

  for(;;)
  {     
    adc_get_multiple_values(adc_raw_sample_array, ADC_RAW_SAMPLE_CNT, 0);

    drawDisplay();
    
    set_duty_by_var_pot();
  }
}

