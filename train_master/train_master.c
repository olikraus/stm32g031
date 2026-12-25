/*
  main.c - U8g2 MUI Menu Application for JLX240160 on STM32G031 (train_master)
           with Hardware SPI @ 16 MHz, 1 kHz Heartbeat on PA5, and Rotary Encoder MUI Navigation
*/

#include "stm32g0xx.h"
#include "delay.h"
#include "sys_util.h"
#include "u8g2.h"
#include "u8x8cb.h"
#include "encoder.h"
#include "mui.h"
#include "mui_u8g2.h"

u8g2_t u8g2;
mui_t mui;
volatile unsigned long SysTickCount = 0;
static uint32_t global_fps = 0;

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

#define I2C_SECTION_CNT 16

#define I2C_STATUS_UNKNOWN    0
#define I2C_STATUS_EMPTY      1
#define I2C_STATUS_NOT_MOVING 2
#define I2C_STATUS_FORWARD    4
#define I2C_STATUS_REVERSE    5

struct i2c_section_struct
{
  uint8_t status;
  uint16_t duty;
  uint16_t train_id;
};

volatile struct i2c_section_struct i2c_section_list[I2C_SECTION_CNT];
volatile uint32_t i2c_rx_cnt = 0;

void i2c_receiver_init(void)
{
  for ( uint8_t i = 0; i < I2C_SECTION_CNT; i++ )
  {
    i2c_section_list[i].status = I2C_STATUS_UNKNOWN;
    i2c_section_list[i].duty = 0;
    i2c_section_list[i].train_id = 0;
  }

  RCC->APBENR1 |= RCC_APBENR1_I2C1EN;
  RCC->IOPENR |= RCC_IOPENR_GPIOBEN;
  __NOP();
  __NOP();

  GPIOB->MODER &= ~(GPIO_MODER_MODE6 | GPIO_MODER_MODE7);
  GPIOB->MODER |= GPIO_MODER_MODE6_1 | GPIO_MODER_MODE7_1;
  GPIOB->OTYPER |= GPIO_OTYPER_OT6 | GPIO_OTYPER_OT7;
  GPIOB->OSPEEDR |= GPIO_OSPEEDR_OSPEED6 | GPIO_OSPEEDR_OSPEED7;
  GPIOB->PUPDR &= ~(GPIO_PUPDR_PUPD6 | GPIO_PUPDR_PUPD7);
  GPIOB->PUPDR |= GPIO_PUPDR_PUPD6_0 | GPIO_PUPDR_PUPD7_0;
  GPIOB->AFR[0] &= ~((0xfUL << (6 * 4)) | (0xfUL << (7 * 4)));
  GPIOB->AFR[0] |= (6UL << (6 * 4)) | (6UL << (7 * 4));

  I2C1->CR1 &= ~I2C_CR1_PE;
  I2C1->TIMINGR = 0xF0421313;
  I2C1->CR1 |= I2C_CR1_GCEN;
  I2C1->CR1 &= ~I2C_CR1_NOSTRETCH;
  I2C1->CR1 |= I2C_CR1_RXIE | I2C_CR1_ADDRIE | I2C_CR1_STOPIE | I2C_CR1_ERRIE;
  I2C1->CR1 |= I2C_CR1_PE;

  NVIC_SetPriority(I2C1_IRQn, 1);
  NVIC_EnableIRQ(I2C1_IRQn);
}

void i2c_store_section_status(uint8_t sec_id, uint8_t status, uint16_t duty, uint16_t tid)
{
  if ( sec_id < I2C_SECTION_CNT )
  {
    i2c_section_list[sec_id].status = status;
    i2c_section_list[sec_id].duty = duty;
    i2c_section_list[sec_id].train_id = tid;
  }
}

void __attribute__ ((interrupt, used)) I2C1_IRQHandler(void)
{
  static uint8_t i2c_rx_buf[8];
  static uint8_t i2c_rx_byte_cnt = 0;
  static uint8_t i2c_rx_valid = 0;

  uint32_t isr = I2C1->ISR;

  if ( isr & I2C_ISR_ADDR )
  {
    I2C1->ICR = I2C_ICR_ADDRCF;
    i2c_rx_byte_cnt = 0;
    i2c_rx_valid = 1;
  }

  if ( isr & I2C_ISR_RXNE )
  {
    uint8_t b = (uint8_t)I2C1->RXDR;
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

  if ( isr & I2C_ISR_STOPF )
  {
    I2C1->ICR = I2C_ICR_STOPCF;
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
  }

  if ( isr & (I2C_ISR_BERR | I2C_ISR_OVR) )
  {
    I2C1->ICR = I2C_ICR_BERRCF | I2C_ICR_OVRCF;
    i2c_rx_valid = 0;
    i2c_rx_cnt = 0;
  }
}

uint8_t global_contrast = 140;
static uint8_t contrast_backup = 140;

uint8_t contrast_ok_btn(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_CURSOR_SELECT)
  {
    u8g2_SetContrast(&u8g2, global_contrast);
    mui_GotoForm(ui, 1, 0);
    return 1;
  }
  return mui_u8g2_btn_goto_wm_fi(ui, msg);
}

uint8_t contrast_cancel_btn(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_CURSOR_SELECT)
  {
    global_contrast = contrast_backup;
    u8g2_SetContrast(&u8g2, global_contrast);
    mui_GotoForm(ui, 1, 0);
    return 1;
  }
  return mui_u8g2_btn_goto_wm_fi(ui, msg);
}

uint8_t muif_contrast_min_max(mui_t *ui, uint8_t msg)
{
  uint8_t return_value = 0;
  mui_u8g2_u8_min_max_t *vmm = (mui_u8g2_u8_min_max_t *)muif_get_data(ui->uif);
  uint8_t *value = mui_u8g2_u8mm_get_valptr(vmm);
  uint8_t min = mui_u8g2_u8mm_get_min(vmm);
  uint8_t max = mui_u8g2_u8mm_get_max(vmm);

  switch(msg)
  {
    case MUIF_MSG_EVENT_NEXT:
      if (ui->is_mud)
      {
        if (*value < max)
        {
          (*value)++;
        }
        return_value = 1;
      }
      else
      {
        return_value = mui_u8g2_u8_min_max_wm_mud_pi(ui, msg);
      }
      break;
    case MUIF_MSG_EVENT_PREV:
      if (ui->is_mud)
      {
        if (*value > min)
        {
          (*value)--;
        }
        return_value = 1;
      }
      else
      {
        return_value = mui_u8g2_u8_min_max_wm_mud_pi(ui, msg);
      }
      break;
    default:
      return_value = mui_u8g2_u8_min_max_wm_mud_pi(ui, msg);
  }
  return return_value;
}

/* Custom MUI callback for Info 1 (General Info & FPS) */
uint8_t show_general_info(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_DRAW)
  {
    u8g2_uint_t x = mui_get_x(ui);
    u8g2_uint_t y = mui_get_y(ui);
    
    char fps_buf[16];
    format_int32(global_fps, fps_buf);

    u8g2_SetFont(&u8g2, u8g2_font_6x12_tr);
    u8g2_DrawStr(&u8g2, x, y, "Display: JLX240160");
    u8g2_DrawStr(&u8g2, x, y + 15, "Controller: STM32G031");
    u8g2_DrawStr(&u8g2, x, y + 30, "Live FPS:");
    u8g2_DrawStr(&u8g2, x + 90, y + 30, fps_buf);
    u8g2_DrawStr(&u8g2, x, y + 45, "Heartbeat: PA5 @ 1kHz");
  }
  return 0;
}

/* Custom MUI callback for Info 2 (Encoder Stats) */
uint8_t show_encoder_stats(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_DRAW)
  {
    u8g2_uint_t x = mui_get_x(ui);
    u8g2_uint_t y = mui_get_y(ui);
    
    char cnt_buf[16];
    format_int32(rotenc_counter, cnt_buf);

    u8g2_SetFont(&u8g2, u8g2_font_6x12_tr);
    u8g2_DrawStr(&u8g2, x, y, "SW Counter:");
    u8g2_DrawStr(&u8g2, x + 90, y, cnt_buf);

    u8g2_DrawStr(&u8g2, x, y + 15, "Button State:");
    u8g2_DrawStr(&u8g2, x + 90, y + 15, rotenc_button_state ? "PRESSED" : "RELEASED");

    u8g2_DrawStr(&u8g2, x, y + 30, "Long Press:");
    u8g2_DrawStr(&u8g2, x + 90, y + 30, ">= 2 sec");

    u8g2_DrawStr(&u8g2, x, y + 45, "Action:");
    u8g2_DrawStr(&u8g2, x + 90, y + 45, "Long Press=Home");
  }
  return 0;
}

uint8_t show_section_status_list(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_DRAW)
  {
    u8g2_uint_t x = mui_get_x(ui);
    u8g2_uint_t y = mui_get_y(ui);
    uint8_t start_idx = mui_get_arg(ui);

    u8g2_SetFont(&u8g2, u8g2_font_6x12_tr);

    char rx_buf[16];
    format_int32(i2c_rx_cnt, rx_buf);
    u8g2_DrawStr(&u8g2, x, y, "I2C RX Count:");
    u8g2_DrawStr(&u8g2, x + 90, y, rx_buf);

    u8g2_DrawStr(&u8g2, x, y + 15, "Sec Status Duty TrainID");

    for (uint8_t r = 0; r < 8; r++)
    {
      uint8_t i = start_idx + r;
      if (i >= I2C_SECTION_CNT) break;

      const char *status_str = "Unk ";
      switch(i2c_section_list[i].status)
      {
        case I2C_STATUS_EMPTY: status_str = "Emp "; break;
        case I2C_STATUS_NOT_MOVING: status_str = "Stop"; break;
        case I2C_STATUS_FORWARD: status_str = "Forw"; break;
        case I2C_STATUS_REVERSE: status_str = "Rev "; break;
        default: status_str = "Unk "; break;
      }

      char duty_buf[16];
      char tid_buf[16];
      format_int32(i2c_section_list[i].duty, duty_buf);
      format_int32(i2c_section_list[i].train_id, tid_buf);

      char sec_label[8];
      sec_label[0] = 'S';
      sec_label[1] = i < 10 ? ('0' + i) : ('0' + (i / 10));
      sec_label[2] = i < 10 ? ':' : ('0' + (i % 10));
      sec_label[3] = i < 10 ? '\0' : ':';
      sec_label[4] = '\0';

      u8g2_DrawStr(&u8g2, x, y + 27 + (r * 12), sec_label);
      u8g2_DrawStr(&u8g2, x + 30, y + 27 + (r * 12), status_str);
      u8g2_DrawStr(&u8g2, x + 80, y + 27 + (r * 12), duty_buf);
      u8g2_DrawStr(&u8g2, x + 140, y + 27 + (r * 12), tid_buf);
    }
  }
  return 0;
}

muif_t muif_list[] = {
  MUIF_U8G2_FONT_STYLE(0, u8g2_font_helvR08_tr),
  MUIF_U8G2_FONT_STYLE(1, u8g2_font_helvB08_tr),
  MUIF_LABEL(mui_u8g2_draw_text),
  MUIF_GOTO(mui_u8g2_btn_goto_w1_pi),
  MUIF_RO("GI", show_general_info),
  MUIF_RO("GS", show_encoder_stats),
  MUIF_RO("SL", show_section_status_list),
  MUIF_BUTTON("GO", mui_u8g2_btn_goto_wm_fi),
  MUIF_U8G2_U8_MIN_MAX("CN", &global_contrast, 128, 154, muif_contrast_min_max),
  MUIF_BUTTON("CO", contrast_ok_btn),
  MUIF_BUTTON("CC", contrast_cancel_btn)
};

fds_t fds_data[] = 

MUI_FORM(1)
MUI_STYLE(1)
MUI_LABEL(10, 15, "TRAIN MASTER CONTROL")
MUI_STYLE(0)
MUI_GOTO(10, 35, 2, "Info 1: General & FPS")
MUI_GOTO(10, 55, 3, "Info 2: Encoder Stats")
MUI_GOTO(10, 75, 5, "Section Status (0-7)")
MUI_GOTO(10, 95, 6, "Section Status (8-15)")
MUI_GOTO(10, 115, 4, "Contrast Setup")

MUI_FORM(2)
MUI_STYLE(1)
MUI_LABEL(10, 15, "Info 1: General Info")
MUI_STYLE(0)
MUI_XY("GI", 10, 35)
MUI_XYAT("GO", 170, 150, 1, " Back ")

MUI_FORM(3)
MUI_STYLE(1)
MUI_LABEL(10, 15, "Info 2: Encoder Stats")
MUI_STYLE(0)
MUI_XY("GS", 10, 35)
MUI_XYAT("GO", 170, 150, 1, " Back ")

MUI_FORM(4)
MUI_STYLE(1)
MUI_LABEL(10, 15, "Contrast Setup")
MUI_STYLE(0)
MUI_LABEL(10, 40, "Contrast (128-154):")
MUI_XY("CN", 130, 40)
MUI_XYAT("CO", 30, 100, 1, " Ok ")
MUI_XYAT("CC", 110, 100, 1, " Cancel ")

MUI_FORM(5)
MUI_STYLE(1)
MUI_LABEL(10, 15, "Sections (0-7)")
MUI_STYLE(0)
MUI_XYA("SL", 10, 25, 0)
MUI_XYAT("GO", 170, 150, 1, " Back ")

MUI_FORM(6)
MUI_STYLE(1)
MUI_LABEL(10, 15, "Sections (8-15)")
MUI_STYLE(0)
MUI_XYA("SL", 10, 25, 8)
MUI_XYAT("GO", 170, 150, 1, " Back ")

;

int main(void)
{
  uint32_t start_ms;
  uint32_t frame_cnt = 0;
  uint32_t fps = 0;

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
  i2c_receiver_init();

  u8g2_Setup_st75256_jlx240160_f(&u8g2, U8G2_R0, u8x8_byte_stm32g0_hw_spi, u8x8_gpio_and_delay_stm32g0);
  u8g2_InitDisplay(&u8g2);
  u8g2_SetPowerSave(&u8g2, 0);

  mui_Init(&mui, &u8g2, fds_data, muif_list, sizeof(muif_list)/sizeof(muif_t));
  mui_GotoForm(&mui, 1, 0);

  start_ms = SysTickCount;

  for (;;)
  {
    /* Handle Encoder Rotation */
    if (rotenc_left)
    {
      mui_PrevField(&mui);
      rotenc_left = 0;
    }
    if (rotenc_right)
    {
      mui_NextField(&mui);
      rotenc_right = 0;
    }

    /* Handle Long Press: Global Home Shortcut (returns to Form 1 from anywhere) */
    if (rotenc_button_is_long)
    {
      mui_GotoForm(&mui, 1, 0);
      rotenc_button_is_long = 0;
      rotenc_button_is_short = 0;
    }

    /* Handle Short Press: Select Menu Item */
    if (rotenc_button_is_short)
    {
      mui_SendSelect(&mui);
      rotenc_button_is_short = 0;
    }

    /* Check whether the contrast setup is active and update contrast value with u8g2 */
    int current_form = mui_GetCurrentFormId(&mui);
    static int prev_form = 1;
    if (current_form == 4)
    {
      if (prev_form != 4)
      {
        contrast_backup = global_contrast;
      }
      u8g2_SetContrast(&u8g2, global_contrast);
    }
    prev_form = current_form;

    u8g2_FirstPage(&u8g2);
    do {
      mui_Draw(&mui);
    } while (u8g2_NextPage(&u8g2));

    frame_cnt++;

    if (SysTickCount - start_ms >= 1000)
    {
      fps = frame_cnt;
      global_fps = fps;
      frame_cnt = 0;
      start_ms = SysTickCount;
    }
  }
}
