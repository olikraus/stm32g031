/* 

  Analog Train Controller with the STM32G031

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

  OLED Display (Software I2C):
    SCL: PA2 (ADC1_IN2 / Software SCL)
    SDA: PA1 (ADC1_IN1 / Software SDA)

  I2C Inter-Board Bus (Hardware I2C1):
    SCL: PB6 (I2C1_SCL, AF6)
    SDA: PB7 (I2C1_SDA, AF6)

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


/* ========================================================================= */
/* include                                                                   */
/* ========================================================================= */

#include "stm32g0xx.h"
#include "delay.h"
#include "sys_util.h"
#include "adc.h"
#include "u8g2.h"


/* ========================================================================= */
/* macro definitions (#define & enums)                                       */
/* ========================================================================= */

#define TIM3_BIT_CNT 11
#define TIM3_ARR ((1<<(TIM3_BIT_CNT))-1)

#define PROBE_STATE_TRANSITION 0
#define PROBE_STATE_LOAD 1
#define TRANSITION_THRESHOLD 90
#define LOAD_THRESHOLD 300

#define ADC_SAMPLE_CNT 128
#define LOW_PASS_BITS 8

#define GRAPH_Y_TOP 34
#define GRAPH_Y_BOTTOM 63
#define GRAPH_HEIGHT (GRAPH_Y_BOTTOM - GRAPH_Y_TOP)

#define ADC_BIT_CNT 12
#define ADC_MAX ((1<<ADC_BIT_CNT)-1)
#define VAR_POT_ZERO_RANGE 10
#define VAR_POT_HALF_THRESHOLD 15U
#define VARPOT_SPEED_CHANGE_DELTA 5U

#define PWM_MODE_DRIVE_BRAKE 0
#define PWM_MODE_DRIVE_COAST 1

#ifndef DRV8876_PWM_MODE
#define DRV8876_PWM_MODE PWM_MODE_DRIVE_COAST
#endif

/* Track Section State Machine States */
typedef enum {
  SECTION_STATE_EMPTY = 0,
  SECTION_STATE_TRANSITION_WAIT,
  SECTION_STATE_TRANSITION_DEBOUNCE,
  SECTION_STATE_NOT_EMPTY_DEBOUNCE,
  SECTION_STATE_PREPARE_DRIVE,
  SECTION_STATE_DRIVE,
  SECTION_STATE_DRIVE_DEBOUNCE,
  SECTION_STATE_PREPARE_EMPTY
} section_state_t;

#define SECTION_TDT 2    /* Transition debounce time (TIM3 cycles) */
#define SECTION_LDT 30   /* Load removed debounce time (TIM3 cycles) */
#define SECTION_NEDT 4   /* Not-empty debounce time (TIM3 cycles) */

/* I2C Multi-Section Protocol */
#define I2C_SECTION_CNT 16

/* I2C Status Constants */
#define I2C_STATUS_UNKNOWN    0
#define I2C_STATUS_EMPTY      1
#define I2C_STATUS_NOT_MOVING 2
#define I2C_STATUS_FORWARD    4
#define I2C_STATUS_REVERSE    5

struct i2c_section_struct
{
  uint8_t status;   /* 0=unknown, 1=empty, 2=not moving, 4=forward, 5=reverse */
  uint16_t duty;
  uint16_t train_id;
};

struct i2c_tx_section_struct
{
  uint8_t address;    /* 0x00 for general call */
  uint8_t section_id; /* value from the global device_id variable */
  uint8_t status;     /* 0=unknown, 1=empty, 2=not moving, 4=forward, 5=reverse */
  uint16_t duty;
  uint16_t train_id;
};

/* Display configuration: uncomment to show I2C section status instead of ADC waveform */
#define DISPLAY_SHOW_I2C_SECTIONS


/* ========================================================================= */
/* forward declarations                                                      */
/* ========================================================================= */

uint8_t u8x8_gpio_and_delay_stm32g0(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);
void tim3_init(uint16_t hz);
void fault_exti_init(void);
void local_adc_init(void);
void adc_sequence_init(void);
void initDisplay(void);
void SWD_Enable(void);
void section_state_machine_init(void);

uint16_t local_adc_get_value(uint8_t ch);
void set_duty_by_var_pot(void);

int32_t low_pass(volatile int32_t *a, int32_t x, int32_t p);
void copy_samples_to_display(void);
void adc_prepare_sample_sequence(void);
void adc_start_slow_sequence(void);
void drv8876_set_forward(void);
void drv8876_set_reverse(void);
void drv8876_set_break(void);
void drv8876_set_coast_transition_probe(uint16_t probe_ticks);
void drv8876_set_coast_load_probe(uint16_t probe_ticks);
void process_transition_probe(void);
void process_load_probe(void);
void process_section_state_machine(void);
void process_mode_update(void);

void i2c_receiver_init(void);
void i2c_tx_start(void);
void i2c_tx_queue_from_section_state(void);
int16_t find_neighbor_section_id(void);
void I2C1_IRQHandler(void);

void SysTick_Handler(void);
void EXTI4_15_IRQHandler(void);
void DMA1_Channel1_IRQHandler(void);

const char *U32ToHex(uint32_t value);
const char *get_section_state_name(section_state_t state);
void drawDisplay(void);

int main(void);


/* ========================================================================= */
/* global variables                                                          */
/* ========================================================================= */

/* U8g2 display graphics context */
/* Written: initDisplay(), drawDisplay() | Read: drawDisplay() */
u8g2_t u8g2;

/* SysTick interrupt tick counter */
/* Written: SysTick_Handler() | Read: (none, tracking/debug) */
volatile unsigned long SysTickCount = 0;

/* Current active driver mode character ('F', 'R', 'B', 'C') */
/* Written: drv8876_set_*() | Read: DMA1_Channel1_IRQHandler(), drawDisplay() */
volatile char driver_mode_current_char = 'C';

/* Requested driver mode character */
/* Written: process_section_state_machine() | Read: process_mode_update() */
volatile char driver_mode_requested_char = 'C';

/* Active drive direction ('F' or 'R') for drive states and predecessor inheritance */
volatile char active_drive_direction = 'F';

/* Current PWM duty cycle setpoint */
/* Written: set_duty_by_var_pot() | Read: (none, tracking) */
volatile uint16_t current_duty = 0;

/* Current probe ticks for coast probing */
/* Written: drv8876_set_coast_*() | Read: process_mode_update() */
volatile uint16_t current_probe_ticks = 25;

/* Calculated TIM3 duty cycle */
/* Written: set_duty_by_var_pot() | Read: drv8876_set_forward(), drv8876_set_reverse(), process_mode_update(), drawDisplay() */
volatile uint16_t tim3_duty = 0;

/* Transition detection flags */
/* Written: process_transition_probe() | Read: drawDisplay() */
volatile uint8_t is_transition_last_cycle = 0;

/* Transition seen flag (T) */
/* Written: drv8876_set_*(), process_transition_probe(), process_section_state_machine() | Read: process_section_state_machine(), drawDisplay() */
volatile uint8_t is_transition_seen = 0;

/* Load detection flags */
/* Written: process_load_probe() | Read: drawDisplay() */
volatile uint8_t is_load_last_cycle = 0;

/* Load seen flag (L) */
/* Written: drv8876_set_*(), process_load_probe(), process_section_state_machine() | Read: process_section_state_machine(), drawDisplay() */
volatile uint8_t is_load_seen = 0;

/* DRV8876 fault detection flag */
/* Written: EXTI4_15_IRQHandler(), process_transition_probe() | Read: process_transition_probe() */
volatile uint8_t is_fault = 0;

/* Coast probe state machine state */
/* Written: drv8876_set_coast_*() | Read: process_mode_update(), DMA1_Channel1_IRQHandler() */
volatile uint8_t probe_state = PROBE_STATE_TRANSITION;

/* Track Section State Machine state */
/* Written: section_state_machine_init(), process_section_state_machine() | Read: process_section_state_machine(), process_mode_update(), drawDisplay() */
volatile section_state_t section_state = SECTION_STATE_EMPTY;

/* Track Section State Machine debounce counter (D) */
/* Written: section_state_machine_init(), process_section_state_machine() | Read: process_section_state_machine(), drawDisplay() */
volatile uint16_t section_debounce_cnt = 0;

/* Remote I2C section status table */
/* Written: i2c_receiver_init(), I2C1_IRQHandler() | Read: application, drawDisplay() */
volatile struct i2c_section_struct i2c_section_list[I2C_SECTION_CNT];

/* Global Train Tracking Variables */
volatile uint16_t train_id = 0;
volatile uint16_t train_max_id = 0;

/* Track Transition Topology */
#define TRANSITIONS_PER_IO_CNT 2
struct section_transition_struct
{
  uint8_t in[TRANSITIONS_PER_IO_CNT];
  uint8_t out[TRANSITIONS_PER_IO_CNT];
};

#define SECTION_TRANSITION_CNT I2C_SECTION_CNT
struct section_transition_struct section_transition_list[SECTION_TRANSITION_CNT] = {
  { {1, 0}, {2, 0} },
  { {2, 0}, {1, 0} }
};

/* Last neighbor section found by find_neighbor_section_id() */
/* Written: find_neighbor_section_id() | Read: drawDisplay() */
volatile int16_t last_neighbor_found = -1;

/* I2C Transmitter Buffers and Flags */
/* Written: i2c_tx_queue_from_section_state(), I2C1_IRQHandler() | Read: I2C1_IRQHandler(), i2c_tx_queue_from_section_state() */
volatile struct i2c_tx_section_struct i2c_tx_send;
volatile uint8_t is_i2c_tx_send_active = 0;
volatile struct i2c_tx_section_struct i2c_tx_queue;
volatile uint8_t is_i2c_tx_queue_filled = 0;
volatile uint8_t i2c_tx_retry_cnt = 0;

/* Global I2C transmission and reception counters */
/* Written: I2C1_IRQHandler() | Read: I2C1_IRQHandler(), drawDisplay() */
volatile uint32_t i2c_rx_cnt = 0;
volatile uint32_t i2c_tx_cnt = 0;

/* Counter for entering SECTION_STATE_EMPTY from PREPARE_EMPTY */
/* Written: process_section_state_machine() | Read: drawDisplay() */
volatile uint32_t section_state_entry_enter_cnt = 0;

/* DMA transfer interrupt counter */
/* Written: DMA1_Channel1_IRQHandler() | Read: (none, debug) */
volatile uint32_t dma_irq_cnt = 0;

/* Raw ADC sample array for current sense (PA3) */
/* Written: DMA1 Channel 1 (Hardware DMA) | Read: copy_samples_to_display(), process_transition_probe(), process_load_probe() */
volatile uint16_t adc_sample_array[ADC_SAMPLE_CNT] __attribute__ ((aligned (4)));

/* Copied sample array for display waveform rendering */
/* Written: copy_samples_to_display() | Read: drawDisplay() */
volatile uint16_t display_sample_array[ADC_SAMPLE_CNT] __attribute__ ((aligned (4)));

/* Minimum sample value across current buffer */
/* Written: copy_samples_to_display() | Read: drawDisplay() */
volatile uint16_t sample_min = 0;

/* Maximum sample value across current buffer */
/* Written: copy_samples_to_display() | Read: drawDisplay() */
volatile uint16_t sample_max = 0;

/* Slow ADC conversion values array (Varpot PA0, VREFINT CH13) */
/* Written: DMA1 Channel 1 (Hardware DMA) | Read: DMA1_Channel1_IRQHandler() */
volatile uint16_t adc_slow_values[2] __attribute__ ((aligned (4)));

/* Low-pass filter state for potentiometer */
/* Written: low_pass() | Read: low_pass() */
volatile int32_t varpot_lp_state = 0;

/* Filtered potentiometer value (PA0) */
/* Written: DMA1_Channel1_IRQHandler() | Read: set_duty_by_var_pot(), drawDisplay() */
volatile uint16_t varpot = 0;

/* Internal reference voltage value (VREFINT, CH13) */
/* Written: DMA1_Channel1_IRQHandler() | Read: drawDisplay() */
volatile uint16_t refint = 0;

/* Device ID set during build/flash (from device_id.c) */
/* Read: drawDisplay() */
extern uint8_t device_id;

volatile uint16_t varpot_duty = 0;
volatile char varpot_direction = 'F';
volatile uint8_t var_pot_state_machine_trigger = 0;

typedef enum {
  VARPOT_STATE_IDLE = 0,
  VARPOT_STATE_DIRECTION_CHANGE,
  VARPOT_STATE_SPEED_CHANGE
} varpot_state_t;

volatile varpot_state_t varpot_state = VARPOT_STATE_IDLE;

static uint16_t var_pot_threshold_filter(uint16_t input, volatile uint8_t *sm_trigger)
{
  static uint16_t g_hyst_output = 0;
  uint16_t prev_output = g_hyst_output;

  if (input > g_hyst_output)
  {
    if ((input - g_hyst_output) > VAR_POT_HALF_THRESHOLD)
    {
      g_hyst_output = input - VAR_POT_HALF_THRESHOLD;
    }
  }
  else
  {
    if ((g_hyst_output - input) > VAR_POT_HALF_THRESHOLD)
    {
      g_hyst_output = input + VAR_POT_HALF_THRESHOLD;
    }
  }

  if (g_hyst_output != prev_output)
  {
    *sm_trigger = 1;
  }
  return g_hyst_output;
}


/* ========================================================================= */
/* init code                                                                 */
/* ========================================================================= */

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

void fault_exti_init(void)
{
  /* Map EXTI line 8 to Port A (EXTI8) */
  EXTI->EXTICR[2] &= ~(0xfUL << 8);

  /* Enable falling-edge trigger for EXTI line 8 */
  EXTI->FTSR1 |= EXTI_FTSR1_FT8;

  /* Unmask interrupt for EXTI line 8 */
  EXTI->IMR1 |= EXTI_IMR1_IM8;

  /* Enable EXTI4_15 IRQ in NVIC */
  NVIC_SetPriority(EXTI4_15_IRQn, 2);
  NVIC_EnableIRQ(EXTI4_15_IRQn);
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

void initDisplay(void)
{
  /* setup display */
  u8g2_Setup_ssd1306_i2c_128x64_noname_f(&u8g2, U8G2_R0, u8x8_byte_sw_i2c, u8x8_gpio_and_delay_stm32g0);
  u8g2_InitDisplay(&u8g2);
  u8g2_SetPowerSave(&u8g2, 0);
}

void SWD_Enable(void)
{
  RCC->APBENR1 |= RCC_APBENR1_DBGEN;
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;
  FLASH->ACR |= FLASH_ACR_DBG_SWEN;

  /* PA13 und PA14: Alternate Function */
  GPIOA->MODER &= ~((3UL << 26) | (3UL << 28));
  GPIOA->MODER |=  ((2UL << 26) | (2UL << 28));

  /* Both Pins: AF0 */
  GPIOA->AFR[1] &= ~((15UL << 20) | (15UL << 24));

  /* PA13 Pull-up, PA14 Pull-down */
  GPIOA->PUPDR &= ~((3UL << 26) | (3UL << 28));
  GPIOA->PUPDR |=  ((1UL << 26) | (2UL << 28));
}

void section_state_machine_init(void)
{
  section_state = SECTION_STATE_EMPTY;
  section_debounce_cnt = 0;
}


/* ========================================================================= */
/* hardware related utility functions                                        */
/* ========================================================================= */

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
  ADC1->SMPR |= ADC_SMPR_SMP1_0 | ADC_SMPR_SMP1_2;              /* 39.5 ADC clock cycles */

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

void update_varpot_parameters(void)
{
    uint16_t adc = varpot;
    uint32_t adc_zero_range = (ADC_MAX * VAR_POT_ZERO_RANGE) / 100;
    
    uint32_t duty_low = (ADC_MAX / 2) - (adc_zero_range / 2);
    uint32_t duty_high = (ADC_MAX / 2) + (adc_zero_range / 2);
    
    if ( adc <= duty_low )
    {
      varpot_direction = 'R';
      if ( duty_low > 0 )
      {
        varpot_duty = ((uint32_t)(duty_low - adc) * TIM3_ARR) / duty_low;
      }
      else
      {
        varpot_duty = TIM3_ARR;
      }
    }
    else if ( adc < duty_high )
    {
      varpot_duty = 0;
    }
    else
    {
      varpot_direction = 'F';
      uint32_t span = ADC_MAX - duty_high;
      if ( span > 0 )
      {
        varpot_duty = ((uint32_t)(adc - duty_high) * TIM3_ARR) / span;
      }
      else
      {
        varpot_duty = TIM3_ARR;
      }
    }
}

void process_varpot_state_machine(void)
{
  uint16_t prev_duty = tim3_duty;
  char prev_dir = driver_mode_current_char;

  /* Safety clamp to ensure tim3_duty never exceeds TIM3_ARR */
  if ( tim3_duty > TIM3_ARR )
  {
    tim3_duty = TIM3_ARR;
  }

  switch ( varpot_state )
  {
    case VARPOT_STATE_IDLE:
      if ( var_pot_state_machine_trigger == 1 )
      {
        if ( varpot_direction != active_drive_direction )
        {
          varpot_state = VARPOT_STATE_DIRECTION_CHANGE;
        }
        else if ( tim3_duty != varpot_duty )
        {
          varpot_state = VARPOT_STATE_SPEED_CHANGE;
        }
        else
        {
          var_pot_state_machine_trigger = 0;
        }
      }
      break;

    case VARPOT_STATE_DIRECTION_CHANGE:
      if ( tim3_duty > 0 )
      {
        if ( tim3_duty > VARPOT_SPEED_CHANGE_DELTA )
        {
          tim3_duty -= VARPOT_SPEED_CHANGE_DELTA;
        }
        else
        {
          tim3_duty = 0;
        }
      }
      else
      {
        /* tim3_duty is 0: safely update active drive direction and start speed change */
        active_drive_direction = varpot_direction;
        varpot_state = VARPOT_STATE_SPEED_CHANGE;
      }
      break;

    case VARPOT_STATE_SPEED_CHANGE:
      if ( varpot_direction != active_drive_direction )
      {
        varpot_state = VARPOT_STATE_DIRECTION_CHANGE;
      }
      else
      {
        driver_mode_requested_char = active_drive_direction;

        if ( tim3_duty < varpot_duty )
        {
          if ( (uint32_t)tim3_duty + VARPOT_SPEED_CHANGE_DELTA < varpot_duty )
          {
            tim3_duty += VARPOT_SPEED_CHANGE_DELTA;
          }
          else
          {
            tim3_duty = varpot_duty;
          }
        }
        else if ( tim3_duty > varpot_duty )
        {
          if ( tim3_duty - varpot_duty > VARPOT_SPEED_CHANGE_DELTA )
          {
            tim3_duty -= VARPOT_SPEED_CHANGE_DELTA;
          }
          else
          {
            tim3_duty = varpot_duty;
          }
        }

        if ( tim3_duty > TIM3_ARR )
        {
          tim3_duty = TIM3_ARR;
        }

        if ( tim3_duty == varpot_duty )
        {
          var_pot_state_machine_trigger = 0;
          varpot_state = VARPOT_STATE_IDLE;
        }
      }
      break;

    default:
      varpot_state = VARPOT_STATE_IDLE;
      break;
  }

  if ( tim3_duty != prev_duty || driver_mode_current_char != prev_dir )
  {
    current_duty = tim3_duty;
    i2c_tx_queue_from_section_state();
  }
}


/* ========================================================================= */
/* interrupt service code (including ISR helper functions)                   */
/* ========================================================================= */

int32_t low_pass(volatile int32_t *a, int32_t x, int32_t p)
{
  int32_t n;
  n = ((1<<LOW_PASS_BITS)-p) * (*a) + p * x ;
  n >>= LOW_PASS_BITS;
  *a = n;
  return n;
}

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

  /* Minimum sampling time (1.5 ADC cycles) for fast initial section sampling */
  ADC1->SMPR &= ~ADC_SMPR_SMP1;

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

void drv8876_set_forward(void)
{
  driver_mode_current_char = 'F';
  uint16_t duty = tim3_duty;
  if ( duty < current_probe_ticks )
    duty = current_probe_ticks;
  if ( duty > TIM3_ARR )
    duty = TIM3_ARR;

#if DRV8876_PWM_MODE == PWM_MODE_DRIVE_COAST
  /* Forward (Drive / Coast): IN2 (CH1, PA6) = Low (4), IN1 (CH2, PA7) = PWM Mode 1 (6) */
  TIM3->CCMR1 = (4 << TIM_CCMR1_OC1M_Pos) | (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM3->CCR1 = 0;
  TIM3->CCR2 = duty;
#else
  /* Forward (Drive / Brake): IN1 (CH2, PA7) = High (5), IN2 (CH1, PA6) = PWM Mode 2 (7) */
  TIM3->CCMR1 = (7 << TIM_CCMR1_OC1M_Pos) | (5 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC1PE;
  TIM3->CCR1 = duty;
  TIM3->CCR2 = 0;
#endif
}

void drv8876_set_reverse(void)
{
  driver_mode_current_char = 'R';
  uint16_t duty = tim3_duty;
  if ( duty < current_probe_ticks )
    duty = current_probe_ticks;
  if ( duty > TIM3_ARR )
    duty = TIM3_ARR;

#if DRV8876_PWM_MODE == PWM_MODE_DRIVE_COAST
  /* Reverse (Drive / Coast): IN1 (CH2, PA7) = Low (4), IN2 (CH1, PA6) = PWM Mode 1 (6) */
  TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | (4 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC1PE;
  TIM3->CCR1 = duty;
  TIM3->CCR2 = 0;
#else
  /* Reverse (Drive / Brake): IN1 (CH2, PA7) = PWM Mode 2 (7), IN2 (CH1, PA6) = High (5) */
  TIM3->CCMR1 = (5 << TIM_CCMR1_OC1M_Pos) | (7 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM3->CCR1 = 0;
  TIM3->CCR2 = duty;
#endif
}

void drv8876_set_break(void)
{
  driver_mode_current_char = 'B';
  /* Break: IN1 = 1, IN2 = 1 (Both outputs forced active/high, OCxM = 5) */
  TIM3->CCMR1 = (5 << TIM_CCMR1_OC1M_Pos) | (5 << TIM_CCMR1_OC2M_Pos);
  TIM3->CCR1 = 0;
  TIM3->CCR2 = 0;
}

void drv8876_set_coast_transition_probe(uint16_t probe_ticks)
{
  driver_mode_current_char = 'C';
  probe_state = PROBE_STATE_TRANSITION;
  if ( probe_ticks > TIM3_ARR )
    probe_ticks = TIM3_ARR;
  current_probe_ticks = probe_ticks;

  /* Coast with Transition Probe: IN1 (CH2) and IN2 (CH1) in PWM Mode 1 (6), both pulse high */
  TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM3->CCR1 = probe_ticks;
  TIM3->CCR2 = probe_ticks;
}

void drv8876_set_coast_load_probe(uint16_t probe_ticks)
{
  driver_mode_current_char = 'C';
  probe_state = PROBE_STATE_LOAD;
  if ( probe_ticks > TIM3_ARR )
    probe_ticks = TIM3_ARR;
  current_probe_ticks = probe_ticks;

  /* Coast with Load Probe: IN1 (CH2) pulses high, IN2 (CH1) = 0 */
  TIM3->CCMR1 = (6 << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE | (6 << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM3->CCR1 = 0;
  TIM3->CCR2 = probe_ticks;
}

/*
  Process transition probe analysis during coast mode.
  Iterates through adc_sample_array to check if any sample exceeds TRANSITION_THRESHOLD.
  Also incorporates fault detection status from EXTI.

  Side Effects:
    - Clears global `is_fault` flag (sets to 0).
    - Updates global `is_transition_last_cycle`.
    - Updates global `is_transition_seen` flag.
*/
void process_transition_probe(void)
{
  uint8_t sample_exceeded_threshold = 0;
  for ( uint16_t i = 0; i < ADC_SAMPLE_CNT; i++ )
  {
    if ( adc_sample_array[i] > TRANSITION_THRESHOLD )
    {
      sample_exceeded_threshold = 1;
      break;
    }
  }

  uint8_t fault_detected = is_fault;
  is_fault = 0; /* clear is_fault right after checking */

  is_transition_last_cycle = (sample_exceeded_threshold || fault_detected) ? 1 : 0;
  is_transition_seen = is_transition_last_cycle;
}

/*
  Process load probe analysis.
  Iterates through adc_sample_array to check if any sample exceeds LOAD_THRESHOLD.

  Side Effects:
    - Updates global `is_load_last_cycle`.
    - Updates global `is_load_seen` flag.
*/
void process_load_probe(void)
{
  uint8_t load_exceeded = 0;
  for ( uint16_t i = 0; i < ADC_SAMPLE_CNT; i++ )
  {
    if ( adc_sample_array[i] > LOAD_THRESHOLD )
    {
      load_exceeded = 1;
      break;
    }
  }

  is_load_last_cycle = load_exceeded ? 1 : 0;
  is_load_seen = load_exceeded;
}

/*
  Track Section State Machine next state calculation per README.md specification.
  Evaluates transition detection (T = is_transition_seen), load detection (L = is_load_seen),
  and debounce counter (D = section_debounce_cnt).
  Sets driver_mode_requested_char accordingly.
*/
void process_section_state_machine(void)
{
  section_state_t prev_state = section_state;
  uint8_t t = is_transition_seen;
  uint8_t l = is_load_seen;

  switch ( section_state )
  {
    case SECTION_STATE_EMPTY:
      if ( t == 1 )
      {
        section_state = SECTION_STATE_TRANSITION_WAIT;
      }
      else if ( l == 1 && t == 0 )
      {
        section_debounce_cnt = SECTION_NEDT;
        section_state = SECTION_STATE_NOT_EMPTY_DEBOUNCE;
      }
      break;

    case SECTION_STATE_TRANSITION_WAIT:
      if ( t == 0 )
      {
        section_debounce_cnt = SECTION_TDT;
        section_state = SECTION_STATE_TRANSITION_DEBOUNCE;
      }
      break;

    case SECTION_STATE_TRANSITION_DEBOUNCE:
      if ( t == 1 )
      {
        section_state = SECTION_STATE_TRANSITION_WAIT;
      }
      else if ( t == 0 )
      {
        if ( section_debounce_cnt > 0 )
        {
          section_debounce_cnt--;
        }
        if ( section_debounce_cnt == 0 )
        {
          section_state = SECTION_STATE_PREPARE_DRIVE;
        }
      }
      break;

    case SECTION_STATE_NOT_EMPTY_DEBOUNCE:
      if ( t == 1 )
      {
        section_state = SECTION_STATE_TRANSITION_WAIT;
      }
      else if ( t == 0 )
      {
        if ( section_debounce_cnt > 0 )
        {
          section_debounce_cnt--;
        }
        if ( section_debounce_cnt == 0 )
        {
          train_max_id++;
          train_id = train_max_id;
          section_state = SECTION_STATE_PREPARE_DRIVE;
        }
      }
      break;

    case SECTION_STATE_PREPARE_DRIVE:
      is_transition_seen = 0;
      section_state = SECTION_STATE_DRIVE;
      break;

    case SECTION_STATE_DRIVE:
      if ( l == 0 )
      {
        section_debounce_cnt = SECTION_LDT;
        section_state = SECTION_STATE_DRIVE_DEBOUNCE;
      }
      break;

    case SECTION_STATE_DRIVE_DEBOUNCE:
      if ( l == 1 )
      {
        section_state = SECTION_STATE_DRIVE;
      }
      else if ( l == 0 )
      {
        if ( section_debounce_cnt > 0 )
        {
          section_debounce_cnt--;
        }
        if ( section_debounce_cnt == 0 )
        {
          section_state = SECTION_STATE_PREPARE_EMPTY;
        }
      }
      break;

    case SECTION_STATE_PREPARE_EMPTY:
      is_transition_seen = 0;
      is_load_seen = 0;
      train_id = 0;
      section_state_entry_enter_cnt++;
      section_state = SECTION_STATE_EMPTY;
      break;

    default:
      section_state = SECTION_STATE_EMPTY;
      section_debounce_cnt = 0;
      break;
  }

  if ( section_state == SECTION_STATE_TRANSITION_WAIT &&
       (prev_state == SECTION_STATE_EMPTY || prev_state == SECTION_STATE_NOT_EMPTY_DEBOUNCE) )
  {
    int16_t neighbor_sec = find_neighbor_section_id();
    if ( neighbor_sec >= 0 && neighbor_sec < I2C_SECTION_CNT &&
         i2c_section_list[neighbor_sec].train_id != 0 )
    {
      train_id = i2c_section_list[neighbor_sec].train_id;
      tim3_duty = i2c_section_list[neighbor_sec].duty;
      if ( tim3_duty > TIM3_ARR )
        tim3_duty = TIM3_ARR;
      active_drive_direction = (i2c_section_list[neighbor_sec].status == I2C_STATUS_REVERSE) ? 'R' : 'F';
      var_pot_state_machine_trigger = 0;
      varpot_state = VARPOT_STATE_IDLE;
    }
    else
    {
      train_max_id++;
      train_id = train_max_id;
      active_drive_direction = varpot_direction;
      var_pot_state_machine_trigger = 1;
    }
  }

  if ( train_id != 0 && (section_state == SECTION_STATE_DRIVE || section_state == SECTION_STATE_DRIVE_DEBOUNCE || section_state == SECTION_STATE_PREPARE_DRIVE) )
  {
    for ( uint8_t i = 0; i < I2C_SECTION_CNT; i++ )
    {
      if ( i == device_id ) continue;
      if ( i2c_section_list[i].train_id == train_id &&
           i2c_section_list[i].status != I2C_STATUS_EMPTY &&
           i2c_section_list[i].status != I2C_STATUS_UNKNOWN )
      {
        section_state = SECTION_STATE_PREPARE_EMPTY;
        break;
      }
    }
  }

  /* Translate section state to requested TIM3 driver mode */
  switch ( section_state )
  {
    case SECTION_STATE_EMPTY:
    case SECTION_STATE_PREPARE_EMPTY:
    case SECTION_STATE_TRANSITION_WAIT:
    case SECTION_STATE_TRANSITION_DEBOUNCE:
    case SECTION_STATE_NOT_EMPTY_DEBOUNCE:
      driver_mode_requested_char = 'C';
      break;

    case SECTION_STATE_PREPARE_DRIVE:
    case SECTION_STATE_DRIVE:
    case SECTION_STATE_DRIVE_DEBOUNCE:
      driver_mode_requested_char = active_drive_direction;
      break;
  }

  if ( section_state != prev_state )
  {
    i2c_tx_queue_from_section_state();
  }
}

/*
  Process requested or current driver mode updates (Forward, Reverse, Break, Coast / Probing).
  Called during slow ADC conversion completion in DMA1_Channel1_IRQHandler.

  Global Inputs:
    - driver_mode_requested_char: Requested motor driver mode ('F', 'R', 'B', 'C')
    - driver_mode_current_char: Active motor driver mode
    - section_state: Current block/section state
    - probe_state: Current probe state (transition vs load)
    - current_probe_ticks: Probe tick duration
    - tim3_duty: Target PWM duty cycle for Timer 3

  Side Effects:
    - Updates motor driver PWM/CCMR settings via drv8876_set_*().
    - Updates active driver mode and probe state machine.
*/
void process_mode_update(void)
{
  /* Check if a mode change is requested */
  if ( driver_mode_requested_char != driver_mode_current_char )
  {
    if ( driver_mode_requested_char == 'F' )
    {
      drv8876_set_forward();
    }
    else if ( driver_mode_requested_char == 'R' )
    {
      drv8876_set_reverse();
    }
    else if ( driver_mode_requested_char == 'B' )
    {
      drv8876_set_break();
    }
    else if ( driver_mode_requested_char == 'C' )
    {
      if ( section_state == SECTION_STATE_TRANSITION_WAIT || section_state == SECTION_STATE_TRANSITION_DEBOUNCE )
      {
        drv8876_set_coast_transition_probe(current_probe_ticks);
      }
      else
      {
        drv8876_set_coast_transition_probe(current_probe_ticks);
      }
    }
  }
  else
  {
    if ( driver_mode_current_char == 'F' )
    {
      uint16_t duty = tim3_duty;
      if ( duty < current_probe_ticks ) duty = current_probe_ticks;
      if ( duty > TIM3_ARR ) duty = TIM3_ARR;
#if DRV8876_PWM_MODE == PWM_MODE_DRIVE_COAST
      TIM3->CCR2 = duty;
#else
      TIM3->CCR1 = duty;
#endif
    }
    else if ( driver_mode_current_char == 'R' )
    {
      uint16_t duty = tim3_duty;
      if ( duty < current_probe_ticks ) duty = current_probe_ticks;
      if ( duty > TIM3_ARR ) duty = TIM3_ARR;
#if DRV8876_PWM_MODE == PWM_MODE_DRIVE_COAST
      TIM3->CCR1 = duty;
#else
      TIM3->CCR2 = duty;
#endif
    }
    else if ( driver_mode_current_char == 'C' )
    {
      /* Already in Coast mode: process probe state machine alternation or forced transition probe */
      if ( section_state == SECTION_STATE_TRANSITION_WAIT || section_state == SECTION_STATE_TRANSITION_DEBOUNCE )
      {
        drv8876_set_coast_transition_probe(current_probe_ticks);
      }
      else
      {
        if ( probe_state == PROBE_STATE_TRANSITION )
        {
          drv8876_set_coast_load_probe(current_probe_ticks);
        }
        else
        {
          drv8876_set_coast_transition_probe(current_probe_ticks);
        }
      }
    }
  }
}

void __attribute__ ((interrupt, used)) SysTick_Handler(void)
{
  SysTickCount++;  
}

void __attribute__ ((interrupt, used)) EXTI4_15_IRQHandler(void)
{
  if ( EXTI->FPR1 & EXTI_FPR1_FPIF8 )
  {
    EXTI->FPR1 = EXTI_FPR1_FPIF8; /* Clear pending flag */
    is_fault = 1;
  }
}

void __attribute__ ((interrupt, used)) DMA1_Channel1_IRQHandler(void)
{
  DMA1->IFCR = DMA_IFCR_CTCIF1 | DMA_IFCR_CGIF1;  /* Clear DMA transfer complete flag */
  dma_irq_cnt++;

  if ( ADC1->CHSELR == (1 << 3) )
  {
    copy_samples_to_display();
    
    if ( driver_mode_current_char == 'C' && probe_state == PROBE_STATE_TRANSITION )
    {
      process_transition_probe();
    }
    else if ( driver_mode_current_char == 'F' || driver_mode_current_char == 'R' || driver_mode_current_char == 'C' )
    {
      process_load_probe();
    }

    adc_start_slow_sequence();
  }
  else
  {
    uint16_t lp = (uint16_t)low_pass(&varpot_lp_state, (int32_t)adc_slow_values[0], 5);
    varpot = var_pot_threshold_filter(lp, &var_pot_state_machine_trigger);
    refint = adc_slow_values[1];

    update_varpot_parameters();
    process_varpot_state_machine();
    process_section_state_machine();
    process_mode_update();

    adc_prepare_sample_sequence();
  }
}


/* ========================================================================= */
/* i2c receiver                                                              */
/* ========================================================================= */

void i2c_receiver_init(void)
{
  /* Clear remote section status table */
  for ( uint8_t i = 0; i < I2C_SECTION_CNT; i++ )
  {
    i2c_section_list[i].status = I2C_STATUS_UNKNOWN;
    i2c_section_list[i].duty = 0;
    i2c_section_list[i].train_id = 0;
  }

  /* Enable clocks for I2C1 and GPIOB */
  RCC->APBENR1 |= RCC_APBENR1_I2C1EN;
  RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
  __NOP();
  __NOP();

  /* Configure PB6 (I2C1_SCL) and PB7 (I2C1_SDA) */
  /* Alternate Function mode (10) */
  GPIOB->MODER &= ~(GPIO_MODER_MODE6 | GPIO_MODER_MODE7);
  GPIOB->MODER |= GPIO_MODER_MODE6_1 | GPIO_MODER_MODE7_1;

  /* Open-Drain output type */
  GPIOB->OTYPER |= GPIO_OTYPER_OT6 | GPIO_OTYPER_OT7;

  /* High speed */
  GPIOB->OSPEEDR |= GPIO_OSPEEDR_OSPEED6 | GPIO_OSPEEDR_OSPEED7;

  /* Pull-up enabled */
  GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPD6 | GPIO_PUPDR_PUPD7);
  GPIOB->PUPDR |= GPIO_PUPDR_PUPD6_0 | GPIO_PUPDR_PUPD7_0;

  /* AF6 (I2C1) on PB6 and PB7 */
  GPIOB->AFR[0] &= ~((0xfUL << (6 * 4)) | (0xfUL << (7 * 4)));
  GPIOB->AFR[0] |= (6UL << (6 * 4)) | (6UL << (7 * 4));

  /* Configure I2C1 */
  I2C1->CR1 &= ~I2C_CR1_PE;

  /* 100 kHz timing at 64 MHz SYSCLK: PRESC=15, SCLDEL=4, SDADEL=2, SCLH=19, SCLL=19 */
  I2C1->TIMINGR = 0xF0421313;

  /* Enable General Call addressing (address 0x00) */
  I2C1->CR1 |= I2C_CR1_GCEN;

  /* Clock stretching must remain enabled (NOSTRETCH = 0) in master mode */
  I2C1->CR1 &= ~I2C_CR1_NOSTRETCH;

  /* Enable interrupts: RXNE, TXIS, ADDR, NACK, STOP, ERR */
  I2C1->CR1 |= I2C_CR1_RXIE | I2C_CR1_TXIE | I2C_CR1_ADDRIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE | I2C_CR1_ERRIE;

  /* Enable peripheral */
  I2C1->CR1 |= I2C_CR1_PE;

  /* Configure NVIC for I2C1 interrupt */
  NVIC_SetPriority(I2C1_IRQn, 1);
  NVIC_EnableIRQ(I2C1_IRQn);
}


/*
  Store section status, duty, and train_id into i2c_section_list if section_id is valid,
  and update train_max_id if received train_id is higher.
*/
void i2c_store_section_status(uint8_t sec_id, uint8_t status, uint16_t duty, uint16_t tid)
{
  if ( sec_id < I2C_SECTION_CNT )
  {
    i2c_section_list[sec_id].status = status;
    i2c_section_list[sec_id].duty = duty;
    i2c_section_list[sec_id].train_id = tid;
    if ( tid > train_max_id )
    {
      train_max_id = tid;
    }
  }
}

/*
  Find neighboring section index using transition matching topology.
  Returns section index (0..15) or -1 if no neighbor section found.
*/
int16_t find_neighbor_section_id(void)
{
  int16_t result = -1;

  if ( device_id >= SECTION_TRANSITION_CNT )
  {
    last_neighbor_found = -1;
    return -1;
  }

  /* Search forward/neighbor matching out-transitions of other sections with in-transitions of current section */
  for ( uint8_t sec_id = 0; sec_id < SECTION_TRANSITION_CNT; sec_id++ )
  {
    if ( sec_id == device_id ) continue;

    for ( uint8_t j = 0; j < TRANSITIONS_PER_IO_CNT; j++ )
    {
      uint8_t tout = section_transition_list[sec_id].out[j];
      if ( tout == 0 ) continue;

      for ( uint8_t i = 0; i < TRANSITIONS_PER_IO_CNT; i++ )
      {
        uint8_t tin = section_transition_list[device_id].in[i];
        if ( tin != 0 && tin == tout )
        {
          if ( i2c_section_list[sec_id].status != I2C_STATUS_EMPTY && i2c_section_list[sec_id].train_id != 0 )
          {
            result = (int16_t)sec_id;
            last_neighbor_found = result;
            return result;
          }
        }
      }
    }
  }

  /* Fallback / reverse search: match neighbor in-transitions with current section out-transitions */
  for ( uint8_t sec_id = 0; sec_id < SECTION_TRANSITION_CNT; sec_id++ )
  {
    if ( sec_id == device_id ) continue;

    for ( uint8_t j = 0; j < TRANSITIONS_PER_IO_CNT; j++ )
    {
      uint8_t tin_neigh = section_transition_list[sec_id].in[j];
      if ( tin_neigh == 0 ) continue;

      for ( uint8_t i = 0; i < TRANSITIONS_PER_IO_CNT; i++ )
      {
        uint8_t tout_curr = section_transition_list[device_id].out[i];
        if ( tout_curr != 0 && tout_curr == tin_neigh )
        {
          if ( i2c_section_list[sec_id].status != I2C_STATUS_EMPTY && i2c_section_list[sec_id].train_id != 0 )
          {
            result = (int16_t)sec_id;
            last_neighbor_found = result;
            return result;
          }
        }
      }
    }
  }

  last_neighbor_found = -1;
  return -1;
}

/* ========================================================================= */
/* i2c transmitter                                                           */
/* ========================================================================= */

static volatile uint8_t i2c_tx_byte_cnt = 0;

/*
  Initiate IRQ-driven General Call master transmission (address 0x00, write, 7 bytes, AUTOEND)
*/
void i2c_tx_start(void)
{
  i2c_tx_byte_cnt = 0;
  /* Configure CR2: General Call address 0x00 (SADD=0), 7 bytes payload, AUTOEND=1, START=1 */
  I2C1->CR2 = (7UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
}

/*
  Derive I2C status and duty from current section state and current duty,
  then atomically populate the transmit queue.
*/
void i2c_tx_queue_from_section_state(void)
{
  uint8_t status;
  uint16_t duty;

  switch ( section_state )
  {
    case SECTION_STATE_EMPTY:
    case SECTION_STATE_PREPARE_EMPTY:
    case SECTION_STATE_TRANSITION_WAIT:
    case SECTION_STATE_TRANSITION_DEBOUNCE:
    case SECTION_STATE_NOT_EMPTY_DEBOUNCE:
      status = I2C_STATUS_EMPTY;
      duty = 0;
      break;

    case SECTION_STATE_PREPARE_DRIVE:
    case SECTION_STATE_DRIVE:
    case SECTION_STATE_DRIVE_DEBOUNCE:
      duty = current_duty;
      if ( duty == 0 )
      {
        status = I2C_STATUS_NOT_MOVING;
      }
      else
      {
        status = (active_drive_direction == 'R') ? I2C_STATUS_REVERSE : I2C_STATUS_FORWARD;
      }
      break;

    default:
      status = I2C_STATUS_UNKNOWN;
      duty = 0;
      break;
  }

  i2c_store_section_status(device_id, status, duty, train_id);

  __disable_irq();

  i2c_tx_queue.address = 0x00;
  i2c_tx_queue.section_id = device_id;
  i2c_tx_queue.status = status;
  i2c_tx_queue.duty = duty;
  i2c_tx_queue.train_id = train_id;
  is_i2c_tx_queue_filled = 1;

  if ( !is_i2c_tx_send_active )
  {
    i2c_tx_send = i2c_tx_queue;
    is_i2c_tx_send_active = 1;
    is_i2c_tx_queue_filled = 0;
    i2c_tx_retry_cnt = 0;

    if ( !(I2C1->ISR & I2C_ISR_BUSY) )
    {
      i2c_tx_start();
    }
  }

  __enable_irq();
}

void __attribute__ ((interrupt, used)) I2C1_IRQHandler(void)
{
  static uint8_t i2c_rx_buf[8];
  static uint8_t i2c_rx_byte_cnt = 0;
  static uint8_t i2c_rx_valid = 0;

  uint32_t isr = I2C1->ISR;

  /* Address matched (General Call or assigned address) */
  if ( isr & I2C_ISR_ADDR )
  {
    I2C1->ICR = I2C_ICR_ADDRCF;
    i2c_rx_byte_cnt = 0;
    i2c_rx_valid = 1;
  }

  /* Receive buffer not empty: read byte without stretching clock */
  if ( isr & I2C_ISR_RXNE )
  {
    uint8_t b = (uint8_t)I2C1->RXDR;

    /* First payload byte must be event code 0x80; otherwise reject the message */
    if ( i2c_rx_byte_cnt == 0 )
    {
      if ( b != 0x80 )
      {
        i2c_rx_valid = 0;
      }
    }

    if ( i2c_rx_byte_cnt < sizeof(i2c_rx_buf) )
    {
      i2c_rx_buf[i2c_rx_byte_cnt] = b;
    }
    i2c_rx_byte_cnt++;
  }

  /* Transmit interrupt status: next payload byte requested by master transmitter */
  if ( isr & I2C_ISR_TXIS )
  {
    if ( is_i2c_tx_send_active )
    {
      switch ( i2c_tx_byte_cnt )
      {
        case 0:
          I2C1->TXDR = 0x80;  /* Custom event code */
          break;
        case 1:
          I2C1->TXDR = i2c_tx_send.section_id;
          break;
        case 2:
          I2C1->TXDR = i2c_tx_send.status;
          break;
        case 3:
          I2C1->TXDR = (uint8_t)(i2c_tx_send.duty >> 8);
          break;
        case 4:
          I2C1->TXDR = (uint8_t)(i2c_tx_send.duty & 0xFF);
          break;
        case 5:
          I2C1->TXDR = (uint8_t)(i2c_tx_send.train_id >> 8);
          break;
        case 6:
          I2C1->TXDR = (uint8_t)(i2c_tx_send.train_id & 0xFF);
          break;
        default:
          I2C1->TXDR = 0;
          break;
      }
      i2c_tx_byte_cnt++;
    }
  }

  /* NACK received (e.g. no receiver acknowledged General Call) */
  if ( isr & I2C_ISR_NACKF )
  {
    I2C1->ICR = I2C_ICR_NACKCF;
    i2c_tx_retry_cnt++;
    if ( i2c_tx_retry_cnt >= 3 )
    {
      /* Abort transmission after bounded retries */
      is_i2c_tx_send_active = 0;
      i2c_tx_cnt = 0;
      I2C1->CR2 = 0;
    }
  }

  /* Arbitration lost (another master is driving the bus) */
  if ( isr & I2C_ISR_ARLO )
  {
    I2C1->ICR = I2C_ICR_ARLOCF;
    I2C1->CR2 = 0;
    i2c_tx_cnt = 0;
    /* is_i2c_tx_send_active remains 1 to retry once winning master completes */
  }

  /* Stop condition detected */
  if ( isr & I2C_ISR_STOPF )
  {
    I2C1->ICR = I2C_ICR_STOPCF;

    /* Valid message has 0x80 event code and exactly 7 data bytes */
    if ( i2c_rx_valid && i2c_rx_byte_cnt == 7 )
    {
      uint8_t sender_id = i2c_rx_buf[1];
      uint8_t status = i2c_rx_buf[2];
      uint16_t duty = ((uint16_t)i2c_rx_buf[3] << 8) | (uint16_t)i2c_rx_buf[4];
      uint16_t tid = ((uint16_t)i2c_rx_buf[5] << 8) | (uint16_t)i2c_rx_buf[6];
      i2c_store_section_status(sender_id, status, duty, tid);
      i2c_rx_cnt++;
    }

    i2c_rx_byte_cnt = 0;
    i2c_rx_valid = 0;

    /* Transmitter state handling upon STOP */
    if ( is_i2c_tx_send_active )
    {
      if ( i2c_tx_byte_cnt == 7 )
      {
        /* Successful transmission complete */
        is_i2c_tx_send_active = 0;
        i2c_tx_byte_cnt = 0;
        i2c_tx_retry_cnt = 0;
        i2c_tx_cnt++;
        I2C1->CR2 = 0;

        /* If queue was filled while sending, start next transmission */
        if ( is_i2c_tx_queue_filled )
        {
          i2c_tx_send = i2c_tx_queue;
          is_i2c_tx_send_active = 1;
          is_i2c_tx_queue_filled = 0;
          i2c_tx_start();
        }
      }
      else
      {
        /* Retry after arbitration loss or bounded NACK */
        if ( i2c_tx_retry_cnt < 3 )
        {
          i2c_tx_start();
        }
      }
    }
  }

  /* Clear error flags (Bus error, Overrun error) */
  if ( isr & (I2C_ISR_BERR | I2C_ISR_OVR) )
  {
    I2C1->ICR = I2C_ICR_BERRCF | I2C_ICR_OVRCF;
    i2c_rx_valid = 0;
    i2c_rx_cnt = 0;
  }
}


/* ========================================================================= */
/* OLED output including display util functions like U32ToHex                */
/* ========================================================================= */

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

const char *get_section_state_name(section_state_t state)
{
  switch ( state )
  {
    case SECTION_STATE_EMPTY: return "EMPTY";
    case SECTION_STATE_TRANSITION_WAIT: return "TR_WAIT";
    case SECTION_STATE_TRANSITION_DEBOUNCE: return "TR_DBNC";
    case SECTION_STATE_NOT_EMPTY_DEBOUNCE: return "NE_DBNC";
    case SECTION_STATE_PREPARE_DRIVE: return "PREP_DRV";
    case SECTION_STATE_DRIVE: return "DRIVE";
    case SECTION_STATE_DRIVE_DEBOUNCE: return "DR_DBNC";
    case SECTION_STATE_PREPARE_EMPTY: return "PREP_EMP";
    default: return "UNKNOWN";
  }
}

const char *format_u16(uint16_t val)
{
    static char buf[6];
    char *p = buf + sizeof(buf) - 1;
    *p = '\0';
    if (val == 0)
    {
        *--p = '0';
    }
    else
    {
        while (val > 0 && p > buf)
        {
            *--p = '0' + (val % 10);
            val /= 10;
        }
    }
    return p;
}

const char *get_varpot_state_name(varpot_state_t state)
{
  switch ( state )
  {
    case VARPOT_STATE_IDLE: return "IDLE";
    case VARPOT_STATE_DIRECTION_CHANGE: return "DIR_CHG";
    case VARPOT_STATE_SPEED_CHANGE: return "SPD_CHG";
    default: return "UNK";
  }
}

void drawDisplay(void)
{
  u8g2_SetFont(&u8g2, u8g2_font_6x12_tf);
  u8g2_ClearBuffer(&u8g2);

  /* Line 1: Device ID, varpot_duty (4 digits), varpot_direction, varpot_state */
  char dir_str[2] = {varpot_direction, 0};
  u8g2_DrawStr(&u8g2, 0, 10, u8x8_u8toa(device_id, 1));
  u8g2_DrawStr(&u8g2, 8, 10, ":");
  u8g2_DrawStr(&u8g2, 16, 10, u8x8_u16toa(varpot_duty, 4));
  u8g2_DrawStr(&u8g2, 46, 10, dir_str);
  u8g2_DrawStr(&u8g2, 54, 10, "-");
  u8g2_DrawStr(&u8g2, 62, 10, get_varpot_state_name(varpot_state));

  /* Line 2: tim3_duty (4 digits), mode, and sample_max (Mx) */
  char mode_str[2] = {driver_mode_current_char, 0};
  u8g2_DrawStr(&u8g2, 0, 20, "D:");
  u8g2_DrawStr(&u8g2, 14, 20, u8x8_u16toa(tim3_duty, 4));
  u8g2_DrawStr(&u8g2, 42, 20, "M:");
  u8g2_DrawStr(&u8g2, 54, 20, mode_str);
  u8g2_DrawStr(&u8g2, 64, 20, "Mx:");
  u8g2_DrawStr(&u8g2, 84, 20, u8x8_u16toa(sample_max, 4));

  /* Line 3: Track Section State Machine state, debounce counter, and probe flags */
  char flags_str[5] = {
    is_transition_last_cycle ? 't' : ' ',
    is_transition_seen ? 'T' : ' ',
    is_load_last_cycle ? 'l' : ' ',
    is_load_seen ? 'L' : ' ',
    0
  };
  u8g2_DrawStr(&u8g2, 0, 30, "S:");
  u8g2_DrawStr(&u8g2, 12, 30, get_section_state_name(section_state));
  u8g2_DrawStr(&u8g2, 66, 30, "D:");
  u8g2_DrawStr(&u8g2, 78, 30, u8x8_u16toa(section_debounce_cnt, 2));
  u8g2_DrawStr(&u8g2, 96, 30, flags_str);

  /* Separator line between status text and waveform graph */
  u8g2_DrawHLine(&u8g2, 0, 32, 128);

#ifdef DISPLAY_SHOW_I2C_SECTIONS
  /* Display first two entries of i2c_section_list (Section 0 and Section 1) plus lowest 3 digits of rx_cnt and section_state_entry_enter_cnt */
  /* Line 4 (y=46): Section 0 status, duty, train_id (least two digits), and ENTRY count (lowest 3 digits) */
  u8g2_DrawStr(&u8g2, 0, 46, "0:S:");
  u8g2_DrawStr(&u8g2, 24, 46, u8x8_u8toa(i2c_section_list[0].status, 1));
  u8g2_DrawStr(&u8g2, 36, 46, "D:");
  u8g2_DrawStr(&u8g2, 50, 46, u8x8_u16toa(i2c_section_list[0].duty, 4));
  u8g2_DrawStr(&u8g2, 80, 46, "T:");
  u8g2_DrawStr(&u8g2, 92, 46, u8x8_u16toa((uint16_t)(i2c_section_list[0].train_id % 100), 2));
  u8g2_DrawStr(&u8g2, 110, 46, u8x8_u16toa((uint16_t)(section_state_entry_enter_cnt % 1000), 3));

  /* Line 5 (y=58): Section 1 status, duty, train_id (least two digits), + RX count (lowest 3 digits) */
  u8g2_DrawStr(&u8g2, 0, 58, "1:S:");
  u8g2_DrawStr(&u8g2, 24, 58, u8x8_u8toa(i2c_section_list[1].status, 1));
  u8g2_DrawStr(&u8g2, 36, 58, "D:");
  u8g2_DrawStr(&u8g2, 50, 58, u8x8_u16toa(i2c_section_list[1].duty, 4));
  u8g2_DrawStr(&u8g2, 80, 58, "T:");
  u8g2_DrawStr(&u8g2, 92, 58, u8x8_u16toa((uint16_t)(i2c_section_list[1].train_id % 100), 2));
  u8g2_DrawStr(&u8g2, 110, 58, u8x8_u16toa((uint16_t)(i2c_rx_cnt % 1000), 3));
#else
  /* Waveform graph: auto-scaled to sample_min..sample_max over y = 34..63 */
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
#endif

  u8g2_SendBuffer(&u8g2);
}


/* ========================================================================= */
/* main function                                                             */
/* ========================================================================= */

int main(void)
{
  RCC->IOPENR |= RCC_IOPENR_GPIOAEN;		/* Enable clock for GPIO Port A */
  __NOP();
  __NOP();

  set_64mhz_sysclk(); 
  
  /*=== PA3: Analog Input (ADC1_IN3) ===*/
  GPIOA->MODER |= GPIO_MODER_MODE3;		/* Analog mode for PA3 (ADC1_IN3) */
  GPIOA->PUPDR &= ~GPIO_PUPDR_PUPD3;		/* No pullup/pulldown */
  
  SysTick->LOAD = 16000*500 - 1;        /* Blink with 4 Hz */
  SysTick->VAL = 0;
  SysTick->CTRL = 7;   /* enable, generate interrupt (SysTick_Handler), do not divide by 2 */
  
  local_adc_init();
  initDisplay();
  section_state_machine_init();
  i2c_receiver_init();

  /* Initial read so varpot and refint have valid values before first TIM3 period */
  varpot = local_adc_get_value(0);
  varpot = var_pot_threshold_filter(varpot, &var_pot_state_machine_trigger);
  update_varpot_parameters();
  refint = local_adc_get_value(13);

  adc_sequence_init();
  tim3_init(500);
  fault_exti_init();

  SWD_Enable();

  for(;;)
  {     
    drawDisplay();
  }
}
