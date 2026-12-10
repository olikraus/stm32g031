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
  TIM3: PWM generation for DRV8876 (IN1/IN2 mode)
  - EN / IN1: PA7 (TIM3_CH2, PWM speed / control)
  - PH / IN2: PA6 (TIM3_CH1, Direction / control)
  - SEP:      PA4 (nSLEEP GPIO output, High to wake driver)
  - POE:      PA5 (PMODE GPIO output, High to select IN1/IN2 mode)
  - FUT:      PA8 (nFAULT GPIO input with pull-up)
*/

#define TIM3_BIT_CNT 11
#define TIM3_ARR ((1<<(TIM3_BIT_CNT))-1)

volatile uint16_t current_pwm_hz = 500;

/*
  WARNING: The PWM frequency (f_pwm) must be between 500 Hz and 10,000 Hz.
  - Below 500 Hz, the 128 ADC samples will complete in less than 75% of the period.
  - Above 10,000 Hz, 128 ADC samples cannot finish within the short PWM period.
*/
uint32_t get_smpr_setting(uint32_t f_pwm) {
  if (f_pwm < 500) f_pwm = 500;
  if (f_pwm > 10000) f_pwm = 10000;

  int32_t ideal = (93750 / f_pwm) - 12; // 12.5 rounded
  
  if (ideal >= 160) return 7; // 160.5 cycles (Code 7) -> f_pwm <= 543 Hz
  if (ideal >= 79)  return 6; // 79.5 cycles  (Code 6) -> 544 Hz <= f_pwm <= 1013 Hz
  if (ideal >= 39)  return 5; // 39.5 cycles  (Code 5) -> 1014 Hz <= f_pwm <= 1785 Hz
  if (ideal >= 19)  return 4; // 19.5 cycles  (Code 4) -> 1786 Hz <= f_pwm <= 3348 Hz
  if (ideal >= 12)  return 3; // 12.5 cycles  (Code 3) -> 3349 Hz <= f_pwm <= 5000 Hz
  if (ideal >= 7)   return 2; // 7.5 cycles   (Code 2) -> 5000 Hz <  f_pwm <= 7812 Hz
  if (ideal >= 3)   return 1; // 3.5 cycles   (Code 1) -> 7812 Hz <  f_pwm <= 13888 Hz
  return 0;                   // 1.5 cycles   (Code 0) -> f_pwm >  13888 Hz
}

void tim3_init(uint16_t hz)
{
  /* WARNING: hz (PWM frequency) should be between 500 and 10000 Hz for optimal ADC sampling */
  current_pwm_hz = hz;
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

  /*=== PA5: POE (PMODE) -> Output, High to select IN1/IN2 mode ===*/
  GPIOA->MODER &= ~GPIO_MODER_MODE5;
  GPIOA->MODER |= GPIO_MODER_MODE5_0;		/* Output mode */
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT5;		/* Push-Pull */
  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED5;	/* Low speed */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD5;		/* No pullup/pulldown */
  GPIOA->BSRR = GPIO_BSRR_BS5;			/* PMODE = 1 (IN1/IN2 mode) */

  /*=== PA6: PH / IN2 (TIM3_CH1) -> Alternate function AF1 ===*/
  GPIOA->MODER &= ~GPIO_MODER_MODE6;
  GPIOA->MODER |= GPIO_MODER_MODE6_1;		/* Alternate Function mode */
  GPIOA->AFR[0] &= ~(0xf << (6*4));
  GPIOA->AFR[0] |= (1 << (6*4));		/* AF1: TIM3_CH1 */
  GPIOA->OTYPER &= ~GPIO_OTYPER_OT6;		/* Push-Pull */
  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED6;	/* Low speed */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD6;		/* No pullup/pulldown */

  /*=== PA7: EN / IN1 (TIM3_CH2) -> Alternate function AF1 ===*/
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

  /*=== TIM3 PWM on Channel 1 and Channel 2 ===*/
  TIM3->CR1 = 0;
  TIM3->CR2 = TIM_CR2_MMS_1;			/* Master mode: TRGO on Update Event (UEV) for ADC */
  TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;	/* Enable Channel 1 and Channel 2 output */
  TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos)	/* PWM Mode 1 for CH1 */
              | TIM_CCMR1_OC1PE
              | (6 << TIM_CCMR1_OC2M_Pos)	/* PWM Mode 1 for CH2 */
              | TIM_CCMR1_OC2PE;		/* Preload enable for CCR1 & CCR2 */
  TIM3->PSC = prescaler - 1;
  TIM3->ARR = TIM3_ARR;
  TIM3->CCR1 = 0;				/* Initial duty CH1: 0 */
  TIM3->CCR2 = 0;				/* Initial duty CH2: 0 */
  TIM3->CR1 = TIM_CR1_ARPE			/* Auto-reload preload enable */
            | TIM_CR1_CEN;			/* Counter enable */
}

/*
  duty:
    0 .. (1<<TIM3_BIT_CNT)-1
*/
volatile char motor_state_char = 'C';

void drv8876_set_break(void)
{
  motor_state_char = 'B';
  /* Break: IN1 = 1, IN2 = 1 (Both outputs forced active/high, OCxM = 5) */
  TIM3->CCMR1 = (5 << TIM_CCMR1_OC1M_Pos) | (5 << TIM_CCMR1_OC2M_Pos);
  TIM3->CCR1 = 0;
  TIM3->CCR2 = 0;
}

void drv8876_set_drive(uint16_t duty, uint8_t is_backward)
{
  if ( duty > TIM3_ARR )
    duty = TIM3_ARR;

  if ( is_backward )
  {
    motor_state_char = 'R';
    /* Reverse: IN1 (CH2, PA7) = PWM Mode 2 (7), IN2 (CH1, PA6) = High (1, Forced Active 5) */
    TIM3->CCMR1 = (5 << TIM_CCMR1_OC1M_Pos) | (7 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
    TIM3->CCR1 = 0;
    TIM3->CCR2 = duty;
  }
  else
  {
    motor_state_char = 'F';
    /* Forward: IN1 (CH2, PA7) = High (1, Forced Active 5), IN2 (CH1, PA6) = PWM Mode 2 (7) */
    TIM3->CCMR1 = (7 << TIM_CCMR1_OC1M_Pos) | (5 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC1PE;
    TIM3->CCR1 = duty;
    TIM3->CCR2 = 0;
  }
}

void drv8876_set_coast_probe(uint16_t probe_ticks)
{
  motor_state_char = 'C';
  if ( probe_ticks > TIM3_ARR )
    probe_ticks = TIM3_ARR;

  /* Coast with Probe: IN1 (CH2) = PWM Mode 1 (6), IN2 (CH1) = PWM Mode 1 (6) */
  TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM3->CCR1 = probe_ticks;
  TIM3->CCR2 = probe_ticks;
}


/*===========================================*/

u8g2_t u8g2;
volatile unsigned long SysTickCount = 0;
volatile uint16_t tim3_duty = 0;


void __attribute__ ((interrupt, used)) SysTick_Handler(void)
{
  SysTickCount++;  
}

#define ADC_SAMPLE_CNT 128

volatile uint32_t dma_irq_cnt = 0;
volatile uint16_t adc_sample_array[ADC_SAMPLE_CNT] __attribute__ ((aligned (4)));
volatile uint16_t display_sample_array[ADC_SAMPLE_CNT] __attribute__ ((aligned (4)));
volatile uint16_t sample_min = 0;
volatile uint16_t sample_max = 0;
volatile uint16_t adc_slow_values[2] __attribute__ ((aligned (4)));
#define LOW_PASS_BITS 8

int32_t low_pass(volatile int32_t *a, int32_t x, int32_t p)
{
  int32_t n;
  n = ((1<<LOW_PASS_BITS)-p) * (*a) + p * x ;
  n >>= LOW_PASS_BITS;
  *a = n;
  return n;
}

volatile int32_t varpot_lp_state = 0;
volatile uint16_t varpot = 0;   /* PA0, ADC_IN0 */
volatile uint16_t refint = 0;   /* VREFINT, ch 13 (~1212 mV) */

void copy_samples_to_display(void)
{
  uint16_t min_val = 4095;
  uint16_t max_val = 0;
  for ( uint16_t i = 0; i < ADC_SAMPLE_CNT; i++ )
  {
    uint16_t val = adc_sample_array[i];
    display_sample_array[i] = val;
    if ( val < min_val )
      min_val = val;
    if ( val > max_val )
      max_val = val;
  }
  sample_min = min_val;
  sample_max = max_val;
}

void local_adc_init(void)
{
  short i;

  /* DMA Clock Enable & Reset */
  RCC->AHBENR |= RCC_AHBENR_DMA1EN;
  __NOP(); __NOP();
  RCC->AHBRSTR |= RCC_AHBRSTR_DMA1RST;
  __NOP(); __NOP();
  RCC->AHBRSTR &= ~RCC_AHBRSTR_DMA1RST;
  __NOP(); __NOP();

  /* ADC Clock Enable & Reset */
  RCC->APBENR2 |= RCC_APBENR2_ADCEN;
  __NOP(); __NOP();
  RCC->APBRSTR2 |= RCC_APBRSTR2_ADCRST;
  __NOP(); __NOP();
  RCC->APBRSTR2 &= ~RCC_APBRSTR2_ADCRST;
  __NOP(); __NOP();

  /* ADC Basic Setup */
  ADC1->IER = 0;
  
  /* Set ADC clock mode to PCLK/4 = 16 MHz while ADC is disabled */
  ADC1->CFGR2 &= ~ADC_CFGR2_CKMODE;
  ADC1->CFGR2 |= ADC_CFGR2_CKMODE_1;

  /* Disable oversampler */
  ADC1->CFGR2 &= ~ADC_CFGR2_OVSE;
  ADC1->CFGR2 &= ~ADC_CFGR2_OVSS;
  ADC1->CFGR2 &= ~ADC_CFGR2_OVSR;

  /* Enable ADC voltage regulator */
  ADC1->CR |= ADC_CR_ADVREGEN;
  delay_micro_seconds(20);

  /* Wake up VREFINT and temperature sensor */
  ADC->CCR &= ~ADC_CCR_PRESC;
  ADC->CCR |= ADC_CCR_VREFEN | ADC_CCR_TSEN;
  __NOP(); __NOP();

  /* Calibration */
  if ((ADC1->CR & ADC_CR_ADEN) != 0)
  {
    ADC1->CR &= (uint32_t)(ADC_CR_ADDIS);
  }
  
  ADC1->CR |= ADC_CR_ADCAL;
  while ((ADC1->ISR & ADC_ISR_EOCAL) == 0)
    ;
  ADC1->ISR |= ADC_ISR_EOCAL;

  for( i = 0; i < 64; i++ )
    __NOP();

  /* Result configuration */
  ADC1->CFGR1 &= ~ADC_CFGR1_ALIGN;
  ADC1->CFGR1 &= ~ADC_CFGR1_RES;

  /* Enable ADC */
  ADC1->ISR |= ADC_ISR_ADRDY;
  ADC1->CR |= ADC_CR_ADEN;
  while ((ADC1->ISR & ADC_ISR_ADRDY) == 0)
    ;
}

uint16_t local_adc_get_value(uint8_t ch)
{
  uint32_t dummyread __attribute__((unused));
  unsigned short timeout = 20000;
  
  if ( (ADC1->CR & ADC_CR_ADEN)==0 )
  {
    local_adc_init();
    return 0;
  }

  /* stop any pending conversion */
  ADC1->CR |= ADC_CR_ADSTP;
  while( ADC1->CR & ADC_CR_ADSTP )
      ;

  dummyread = ADC1->DR;

  /* CONFIGURE ADC for software single conversion */
  ADC1->CFGR1 &= ~ADC_CFGR1_DMAEN;
  ADC1->CFGR1 &= ~ADC_CFGR1_CONT;
  ADC1->CFGR1 &= ~ADC_CFGR1_EXTEN;
  ADC1->CHSELR = 1 << ch;
  
  ADC1->SMPR &= ~ADC_SMPR_SMP1;
  ADC1->SMPR &= ~ADC_SMPR_SMP2;
  ADC1->SMPR |= ADC_SMPR_SMP1_0 | ADC_SMPR_SMP1_2;              // 39.5 ADC clock cycles

  /* DO CONVERSION */
  ADC1->CR |= ADC_CR_ADSTART;
  while ((ADC1->ISR & ADC_ISR_EOC) == 0)
  {
    if ( timeout == 0 )
      return 0;
    timeout--;
  }
  return ADC1->DR;
}

void adc_prepare_sample_sequence(void)
{
  /* Stop any active conversion */
  if ( ADC1->CR & ADC_CR_ADSTART )
  {
    ADC1->CR |= ADC_CR_ADSTP;
    while ( ADC1->CR & ADC_CR_ADSTP )
      ;
  }

  /* Dummy read */
  (void)ADC1->DR;

  /* Select Channel 3 (PA3, Current Sense) */
  ADC1->CHSELR = 1 << 3;

  /* 
    Goal: The 128 samples span approximately 75% (3/4) of the PWM period.
    Max range of the 128 samples is kept below 90% of the PWM period to 
    leave sufficient time for copying the array, reading the varpot, and 
    reading the bandgap reference in the DMA interrupt handler.
  */
  uint32_t smpr_code = get_smpr_setting(current_pwm_hz);
  ADC1->SMPR &= ~ADC_SMPR_SMP1;
  ADC1->SMPR |= (smpr_code << ADC_SMPR_SMP1_Pos);

  /* Configure ADC: one-shot DMA mode, continuous conversion */
  ADC1->CFGR1 &= ~ADC_CFGR1_DMACFG;   /* One-shot DMA mode */
  ADC1->CFGR1 |= ADC_CFGR1_DMAEN;     /* Enable DMA in ADC */
  ADC1->CFGR1 |= ADC_CFGR1_CONT;      /* Continuous conversion */

  /* Configure hardware trigger TRG3 (TIM3_TRGO) on rising edge */
  ADC1->CFGR1 &= ~ADC_CFGR1_EXTSEL;
  ADC1->CFGR1 |= ADC_CFGR1_EXTSEL_0 | ADC_CFGR1_EXTSEL_1;   /* 011: TRG3 = TIM3_TRGO */
  ADC1->CFGR1 &= ~ADC_CFGR1_EXTEN;
  ADC1->CFGR1 |= ADC_CFGR1_EXTEN_0;                          /* 01: Rising edge */

  /* Configure DMA1 Channel 1 for ADC_SAMPLE_CNT transfers */
  DMA1_Channel1->CCR = 0;             /* Disable channel */
  DMA1->IFCR = DMA_IFCR_CTCIF1 | DMA_IFCR_CGIF1; /* Clear flags */
  DMA1_Channel1->CNDTR = ADC_SAMPLE_CNT;
  DMA1_Channel1->CPAR = (uint32_t)&(ADC1->DR);
  DMA1_Channel1->CMAR = (uint32_t)adc_sample_array;
  DMA1_Channel1->CCR = DMA_CCR_PL        /* Highest priority */
                     | DMA_CCR_TCIE      /* Transfer Complete Interrupt Enable */
                     | DMA_CCR_MINC      /* Memory increment */
                     | DMA_CCR_MSIZE_0   /* 16-bit memory access */
                     | DMA_CCR_PSIZE_0   /* 16-bit peripheral access */
                     | DMA_CCR_EN;       /* Enable DMA Channel 1 */

  /* Arm the ADC: waiting for TIM3 TRGO */
  ADC1->CR |= ADC_CR_ADSTART;
}

/*
  Start software-triggered DMA sequence to read PA0 (varpot) and CH13 (bandgap reference).
  Non-blocking: starts ADC and exits; completion triggers DMA1_Channel1_IRQHandler.
*/
void adc_start_slow_sequence(void)
{
  /* Stop continuous mode from previous phase if still active */
  if ( ADC1->CR & ADC_CR_ADSTART )
  {
    ADC1->CR |= ADC_CR_ADSTP;
    while ( ADC1->CR & ADC_CR_ADSTP )
      ;
  }

  /* Dummy read */
  (void)ADC1->DR;

  /* Select Channel 0 (PA0, Varpot) and Channel 13 (VREFINT, Bandgap) */
  ADC1->CHSELR = (1 << 0) | (1 << 13);

  /* Sampling time for slow channels: 39.5 ADC cycles */
  ADC1->SMPR &= ~ADC_SMPR_SMP1;
  ADC1->SMPR |= ADC_SMPR_SMP1_0 | ADC_SMPR_SMP1_2;

  /* Configure ADC: one-shot DMA mode, single sequence (not continuous), software triggered */
  ADC1->CFGR1 &= ~ADC_CFGR1_DMACFG;   /* One-shot DMA mode */
  ADC1->CFGR1 |= ADC_CFGR1_DMAEN;     /* Enable DMA in ADC */
  ADC1->CFGR1 &= ~ADC_CFGR1_CONT;     /* Single scan of the 2 channels */
  ADC1->CFGR1 &= ~ADC_CFGR1_EXTEN;    /* Software trigger */

  /* Configure DMA1 Channel 1 for 2 transfers into adc_slow_values */
  DMA1_Channel1->CCR = 0;             /* Disable channel */
  DMA1->IFCR = DMA_IFCR_CTCIF1 | DMA_IFCR_CGIF1; /* Clear flags */
  DMA1_Channel1->CNDTR = 2;
  DMA1_Channel1->CPAR = (uint32_t)&(ADC1->DR);
  DMA1_Channel1->CMAR = (uint32_t)adc_slow_values;
  DMA1_Channel1->CCR = DMA_CCR_PL        /* Highest priority */
                     | DMA_CCR_TCIE      /* Transfer Complete Interrupt Enable */
                     | DMA_CCR_MINC      /* Memory increment */
                     | DMA_CCR_MSIZE_0   /* 16-bit memory access */
                     | DMA_CCR_PSIZE_0   /* 16-bit peripheral access */
                     | DMA_CCR_EN;       /* Enable DMA Channel 1 */

  /* Start conversion immediately */
  ADC1->CR |= ADC_CR_ADSTART;
}

void adc_sequence_init(void)
{
  /* Connect DMAMUX1 Channel 0 to ADC (DMA Request ID 5 = ADC) */
  DMAMUX1_Channel0->CCR = 5 << DMAMUX_CxCR_DMAREQ_ID_Pos;

  /* Enable DMA1 Channel 1 interrupt in NVIC */
  NVIC_SetPriority(DMA1_Channel1_IRQn, 1);
  NVIC_EnableIRQ(DMA1_Channel1_IRQn);

  /* Arm the first sample sequence */
  adc_prepare_sample_sequence();
}

/*
  DMA1_Channel1_IRQHandler:
  - If ADC1->CHSELR == (1<<3): Phase A (128 samples PA3) completed
    -> copy samples to display buffer, compute min/max
    -> start Phase B (PA0 & CH13) via DMA
  - Else: Phase B completed
    -> store varpot & refint
    -> re-arm Phase A for next TIM3 UEV
*/
void __attribute__ ((interrupt, used)) DMA1_Channel1_IRQHandler(void)
{
  DMA1->IFCR = DMA_IFCR_CTCIF1 | DMA_IFCR_CGIF1;  /* Clear DMA transfer complete flag */
  dma_irq_cnt++;

  if ( ADC1->CHSELR == (1 << 3) )
  {
    copy_samples_to_display();
    adc_start_slow_sequence();
  }
  else
  {
    varpot = (uint16_t)low_pass(&varpot_lp_state, (int32_t)adc_slow_values[0], 11);
    refint = adc_slow_values[1];

    adc_prepare_sample_sequence();
  }
}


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
  uint16_t supply = refint > 0 ? (4095UL*1212UL)/refint : 0;

  u8g2_SetFont(&u8g2, u8g2_font_6x12_tf);
  u8g2_ClearBuffer(&u8g2);

  /* Line 1: PA0 (Varpot), State (F/R/C), Duty, System Clock */
  char state_str[2] = {motor_state_char, 0};
  u8g2_DrawStr(&u8g2, 0, 10, "P0:");
  u8g2_DrawStr(&u8g2, 18, 10, u8x8_u16toa(varpot, 4));
  u8g2_DrawStr(&u8g2, 44, 10, state_str);
  u8g2_DrawStr(&u8g2, 54, 10, "D:");
  u8g2_DrawStr(&u8g2, 66, 10, u8x8_u16toa(tim3_duty, 4));
  u8g2_DrawStr(&u8g2, 94, 10, u8x8_u8toa(SystemCoreClock/1000000, 2));
  u8g2_DrawStr(&u8g2, 108, 10, "M");

  /* Line 2: Supply voltage, Sample min and max */
  u8g2_DrawStr(&u8g2, 0, 20, "V:");
  u8g2_DrawStr(&u8g2, 14, 20, u8x8_u16toa(supply, 4));
  u8g2_DrawStr(&u8g2, 44, 20, "m:");
  u8g2_DrawStr(&u8g2, 56, 20, u8x8_u16toa(sample_min, 4));
  u8g2_DrawStr(&u8g2, 86, 20, "M:");
  u8g2_DrawStr(&u8g2, 98, 20, u8x8_u16toa(sample_max, 4));

  /* Separator line between status text and waveform graph */
  u8g2_DrawHLine(&u8g2, 0, 22, 128);

  /* Waveform graph: auto-scaled to sample_min..sample_max over y = 24..63 */
  #define GRAPH_Y_TOP 24
  #define GRAPH_Y_BOTTOM 63
  #define GRAPH_HEIGHT (GRAPH_Y_BOTTOM - GRAPH_Y_TOP)

  uint16_t min_v = sample_min;
  uint16_t max_v = sample_max;
  uint32_t diff = max_v - min_v;

  for ( uint16_t x = 0; x < ADC_SAMPLE_CNT && x < 128; x++ )
  {
    uint16_t val = display_sample_array[x];
    uint8_t y;
    if ( diff > 0 )
    {
      uint32_t normalized = (uint32_t)(val - min_v) * GRAPH_HEIGHT;
      y = GRAPH_Y_BOTTOM - (normalized / diff);
    }
    else
    {
      y = GRAPH_Y_BOTTOM - (GRAPH_HEIGHT / 2);
    }
    u8g2_DrawPixel(&u8g2, x, y);
  }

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
#define VAR_POT_SLEEP_RANGE 6

void set_duty_by_var_pot(void)
{
    uint16_t adc = varpot;
    uint32_t adc_zero_range = (ADC_MAX * VAR_POT_ZERO_RANGE) / 100;
    uint32_t adc_sleep_range = (ADC_MAX * VAR_POT_SLEEP_RANGE) / 100;
    
    uint32_t duty_low = (ADC_MAX / 2) - (adc_zero_range / 2);
    uint32_t duty_high = (ADC_MAX / 2) + (adc_zero_range / 2);

    uint32_t sleep_low = (ADC_MAX / 2) - (adc_sleep_range / 2);
    uint32_t sleep_high = (ADC_MAX / 2) + (adc_sleep_range / 2);
    
    tim3_duty = 0;

    if ( adc <= duty_low )
    {
      if ( duty_low > 0 )
      {
        tim3_duty = ((uint32_t)(duty_low - adc) * TIM3_ARR) / duty_low;
      }
      else
      {
        tim3_duty = TIM3_ARR;
      }
      drv8876_set_drive(tim3_duty, 1);
    }
    else if ( adc < sleep_low )
    {
      tim3_duty = 0;
      drv8876_set_break();
    }
    else if ( adc <= sleep_high )
    {
      tim3_duty = 0;
      drv8876_set_coast_probe(50); /* 50 ticks (~48.8 us) probe pulse at UEV */
    }
    else if ( adc < duty_high )
    {
      tim3_duty = 0;
      drv8876_set_break();
    }
    else
    {
      uint32_t span = ADC_MAX - duty_high;
      if ( span > 0 )
      {
        tim3_duty = ((uint32_t)(adc - duty_high) * TIM3_ARR) / span;
      }
      else
      {
        tim3_duty = TIM3_ARR;
      }
      drv8876_set_drive(tim3_duty, 0);
    }

    /* nSLEEP (PA4) kept permanently High */
    GPIOA->BSRR = GPIO_BSRR_BS4;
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
  
  local_adc_init();
  initDisplay();

  /* Initial read so varpot and refint have valid values before first TIM3 period */
  varpot = local_adc_get_value(0);
  refint = local_adc_get_value(13);

  adc_sequence_init();
  tim3_init(500);


  SWD_Enable();

  for(;;)
  {     
    // adc_get_multiple_values(adc_raw_sample_array, ADC_RAW_SAMPLE_CNT, 0);

    drawDisplay();
    
    set_duty_by_var_pot();
  }
}

