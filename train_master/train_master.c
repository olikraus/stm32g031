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
  I2C1->CR1 |= I2C_CR1_RXIE | I2C_CR1_TXIE | I2C_CR1_ADDRIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE | I2C_CR1_ERRIE;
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

struct i2c_cmd_struct
{
  uint8_t direction;
  uint16_t duty;
  uint16_t train_id;
};

volatile struct i2c_cmd_struct i2c_cmd_send;
volatile uint8_t is_i2c_cmd_send_active = 0;
volatile struct i2c_cmd_struct i2c_cmd_queue;
volatile uint8_t is_i2c_cmd_queue_filled = 0;
static volatile uint8_t i2c_cmd_tx_byte_cnt = 0;
volatile uint8_t i2c_cmd_retry_cnt = 0;

void i2c_send_speed_cmd(char direction, uint16_t duty, uint16_t train_id)
{
  __disable_irq();

  i2c_cmd_queue.direction = (uint8_t)direction;
  i2c_cmd_queue.duty = duty;
  i2c_cmd_queue.train_id = train_id;
  is_i2c_cmd_queue_filled = 1;

  if ( !is_i2c_cmd_send_active )
  {
    i2c_cmd_send = i2c_cmd_queue;
    is_i2c_cmd_send_active = 1;
    is_i2c_cmd_queue_filled = 0;
    i2c_cmd_retry_cnt = 0;

    if ( !(I2C1->ISR & I2C_ISR_BUSY) )
    {
      i2c_cmd_tx_byte_cnt = 0;
      I2C1->CR2 = (6UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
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

  if ( isr & I2C_ISR_TXIS )
  {
    if ( is_i2c_cmd_send_active )
    {
      switch ( i2c_cmd_tx_byte_cnt )
      {
        case 0: I2C1->TXDR = 0x81; break;
        case 1: I2C1->TXDR = i2c_cmd_send.direction; break;
        case 2: I2C1->TXDR = (uint8_t)(i2c_cmd_send.duty >> 8); break;
        case 3: I2C1->TXDR = (uint8_t)(i2c_cmd_send.duty & 0xFF); break;
        case 4: I2C1->TXDR = (uint8_t)(i2c_cmd_send.train_id >> 8); break;
        case 5: I2C1->TXDR = (uint8_t)(i2c_cmd_send.train_id & 0xFF); break;
        default: I2C1->TXDR = 0; break;
      }
      i2c_cmd_tx_byte_cnt++;
    }
  }

  if ( isr & I2C_ISR_NACKF )
  {
    I2C1->ICR = I2C_ICR_NACKCF;
    i2c_cmd_retry_cnt++;
    if ( i2c_cmd_retry_cnt >= 3 )
    {
      is_i2c_cmd_send_active = 0;
      I2C1->CR2 = 0;
    }
  }

  if ( isr & I2C_ISR_ARLO )
  {
    I2C1->ICR = I2C_ICR_ARLOCF;
    I2C1->CR2 = 0;
    /* Will retry once current transaction finishes */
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

    if ( is_i2c_cmd_send_active )
    {
      if ( i2c_cmd_tx_byte_cnt == 6 )
      {
        is_i2c_cmd_send_active = 0;
        i2c_cmd_tx_byte_cnt = 0;
        i2c_cmd_retry_cnt = 0;
        I2C1->CR2 = 0;

        if ( is_i2c_cmd_queue_filled )
        {
          i2c_cmd_send = i2c_cmd_queue;
          is_i2c_cmd_send_active = 1;
          is_i2c_cmd_queue_filled = 0;
          i2c_cmd_tx_byte_cnt = 0;
          I2C1->CR2 = (6UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
        }
      }
      else
      {
        if ( i2c_cmd_retry_cnt < 3 )
        {
          i2c_cmd_tx_byte_cnt = 0;
          I2C1->CR2 = (6UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
        }
        else
        {
          is_i2c_cmd_send_active = 0;
          i2c_cmd_tx_byte_cnt = 0;
          I2C1->CR2 = 0;
        }
      }
    }
    else if ( is_i2c_cmd_queue_filled )
    {
      i2c_cmd_send = i2c_cmd_queue;
      is_i2c_cmd_send_active = 1;
      is_i2c_cmd_queue_filled = 0;
      i2c_cmd_retry_cnt = 0;
      i2c_cmd_tx_byte_cnt = 0;
      I2C1->CR2 = (6UL << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    }
  }

  if ( isr & (I2C_ISR_BERR | I2C_ISR_OVR) )
  {
    I2C1->ICR = I2C_ICR_BERRCF | I2C_ICR_OVRCF;
    i2c_rx_valid = 0;
    is_i2c_cmd_send_active = 0;
    I2C1->CR2 = 0;
  }
}

uint8_t global_contrast = 140;
static uint8_t contrast_backup = 140;

uint8_t global_max_duty_idx = 1; /* Default: index 1 -> 500 */
static uint8_t max_duty_idx_backup = 1;
const uint16_t max_duty_options[5] = { 200, 500, 1000, 1500, 2000 };
const char * const max_duty_strings[5] = { " 200 ", " 500 ", " 1000 ", " 1500 ", " 2000 " };
uint16_t global_max_duty = 500;

uint8_t setup_ok_btn(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_CURSOR_SELECT)
  {
    contrast_backup = global_contrast;
    max_duty_idx_backup = global_max_duty_idx;
    global_max_duty = max_duty_options[global_max_duty_idx];
    u8g2_SetContrast(&u8g2, global_contrast);
    mui_GotoForm(ui, 1, 0);
    return 1;
  }
  return mui_u8g2_btn_goto_wm_fi(ui, msg);
}

uint8_t setup_cancel_btn(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_CURSOR_SELECT)
  {
    global_contrast = contrast_backup;
    global_max_duty_idx = max_duty_idx_backup;
    global_max_duty = max_duty_options[global_max_duty_idx];
    u8g2_SetContrast(&u8g2, global_contrast);
    mui_GotoForm(ui, 1, 0);
    return 1;
  }
  return mui_u8g2_btn_goto_wm_fi(ui, msg);
}

uint8_t muif_max_duty_select(mui_t *ui, uint8_t msg)
{
  mui_u8g2_u8_min_max_t *vmm = (mui_u8g2_u8_min_max_t *)muif_get_data(ui->uif);
  uint8_t *value = mui_u8g2_u8mm_get_valptr(vmm);
  uint8_t min = mui_u8g2_u8mm_get_min(vmm);
  uint8_t max = mui_u8g2_u8mm_get_max(vmm);

  switch (msg)
  {
    case MUIF_MSG_DRAW:
    {
      if (*value > max) *value = max;
      if (*value < min) *value = min;
      const char *text = max_duty_strings[*value];
      u8g2_t *u8g2 = mui_get_U8g2(ui);
      mui_u8g2_draw_button_pi(ui, u8g2_GetStrWidth(u8g2, text) + 1, 1, text);
      return 0;
    }
    case MUIF_MSG_EVENT_NEXT:
      if (ui->is_mud)
      {
        if (*value < max)
        {
          (*value)++;
          global_max_duty = max_duty_options[*value];
        }
        return 1;
      }
      return mui_u8g2_u8_min_max_wm_mud_pi(ui, msg);

    case MUIF_MSG_EVENT_PREV:
      if (ui->is_mud)
      {
        if (*value > min)
        {
          (*value)--;
          global_max_duty = max_duty_options[*value];
        }
        return 1;
      }
      return mui_u8g2_u8_min_max_wm_mud_pi(ui, msg);

    default:
      return mui_u8g2_u8_min_max_wm_mud_pi(ui, msg);
  }
  return 0;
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

int8_t global_speed_control = 0;

void train_master_send_speed_broadcast(int8_t speed_val)
{
  char dir;
  uint16_t duty;
  if ( speed_val > 0 )
  {
    dir = 'F';
    duty = (uint16_t)(((uint32_t)speed_val * global_max_duty) / 100);
  }
  else if ( speed_val < 0 )
  {
    dir = 'R';
    duty = (uint16_t)(((uint32_t)(-speed_val) * global_max_duty) / 100);
  }
  else
  {
    dir = 'F';
    duty = 0;
  }
  i2c_send_speed_cmd(dir, duty, 0);
}

uint8_t show_speed_control_train_list(mui_t *ui, uint8_t msg)
{
  if (msg == MUIF_MSG_DRAW)
  {
    u8g2_uint_t x = mui_get_x(ui);
    u8g2_uint_t y = mui_get_y(ui);

    u8g2_SetFont(&u8g2, u8g2_font_6x12_tr);
    u8g2_DrawStr(&u8g2, x, y, "Active Trains:");
    u8g2_DrawStr(&u8g2, x, y + 14, "Sec TrID Dir  Duty");

    uint8_t count = 0;
    for (uint8_t i = 0; i < I2C_SECTION_CNT; i++)
    {
      if (i2c_section_list[i].train_id != 0)
      {
        char sec_buf[8];
        sec_buf[0] = 'S';
        sec_buf[1] = i < 10 ? ('0' + i) : ('0' + (i / 10));
        sec_buf[2] = i < 10 ? '\0' : ('0' + (i % 10));
        sec_buf[3] = '\0';

        char tid_buf[8];
        format_int32(i2c_section_list[i].train_id, tid_buf);

        const char *dir_str = " - ";
        if (i2c_section_list[i].status == I2C_STATUS_FORWARD) dir_str = " F ";
        else if (i2c_section_list[i].status == I2C_STATUS_REVERSE) dir_str = " R ";
        else if (i2c_section_list[i].status == I2C_STATUS_NOT_MOVING) dir_str = "Stp";

        char duty_buf[16];
        format_int32(i2c_section_list[i].duty, duty_buf);

        u8g2_DrawStr(&u8g2, x, y + 26 + (count * 12), sec_buf);
        u8g2_DrawStr(&u8g2, x + 24, y + 26 + (count * 12), tid_buf);
        u8g2_DrawStr(&u8g2, x + 54, y + 26 + (count * 12), dir_str);
        u8g2_DrawStr(&u8g2, x + 78, y + 26 + (count * 12), duty_buf);

        count++;
        if (count >= 7) break;
      }
    }

    if (count == 0)
    {
      u8g2_DrawStr(&u8g2, x, y + 30, "(None detected)");
    }

    /* Vertical dividing line between left train list and right speed control */
    u8g2_DrawVLine(&u8g2, x + 120, y - 5, 120);
  }
  return 0;
}

uint8_t muif_speed_control_widget(mui_t *ui, uint8_t msg)
{
  mui_u8g2_s8_min_max_t *vmm = (mui_u8g2_s8_min_max_t *)muif_get_data(ui->uif);
  int8_t *value = mui_u8g2_s8mm_get_valptr(vmm);
  int8_t min = mui_u8g2_s8mm_get_min(vmm);
  int8_t max = mui_u8g2_s8mm_get_max(vmm);

  switch (msg)
  {
    case MUIF_MSG_DRAW:
    {
      /* 1. Draw standard MUI button (frame without inv when unfocused, inv when focused, inv + xframe when editing) */
      mui_u8g2_s8_min_max_wm_mud_pi(ui, msg);

      /* 2. Draw details below the button */
      const char *dir_str = "STOP";
      uint16_t duty = 0;
      if (*value > 0)
      {
        dir_str = "FWD ";
        duty = (uint16_t)(((uint32_t)*value * global_max_duty) / 100);
      }
      else if (*value < 0)
      {
        dir_str = "REV ";
        duty = (uint16_t)(((uint32_t)(-*value) * global_max_duty) / 100);
      }

      char duty_buf[16];
      format_int32(duty, duty_buf);

      char max_buf[16];
      format_int32(global_max_duty, max_buf);

      u8g2_SetFont(&u8g2, u8g2_font_6x12_tr);
      u8g2_DrawStr(&u8g2, 136, 60, "Dir:  ");
      u8g2_DrawStr(&u8g2, 172, 60, dir_str);

      u8g2_DrawStr(&u8g2, 136, 74, "Duty: ");
      u8g2_DrawStr(&u8g2, 172, 74, duty_buf);

      u8g2_DrawStr(&u8g2, 136, 88, "Max:  ");
      u8g2_DrawStr(&u8g2, 172, 88, max_buf);

      /* Bar gauge: centered at 136 + 46 = 182 */
      u8g2_DrawFrame(&u8g2, 136, 100, 93, 10);
      u8g2_DrawVLine(&u8g2, 182, 100, 10); /* center mark */
      if (*value > 0)
      {
        int w = ((int)*value * 46) / 100;
        u8g2_DrawBox(&u8g2, 182, 102, w, 6);
      }
      else if (*value < 0)
      {
        int w = ((- (int)*value) * 46) / 100;
        u8g2_DrawBox(&u8g2, 182 - w, 102, w, 6);
      }
      return 0;
    }

    case MUIF_MSG_EVENT_NEXT:
      if (ui->is_mud)
      {
        if (*value < max)
        {
          (*value)++;
          train_master_send_speed_broadcast(*value);
        }
        return 1;
      }
      return mui_u8g2_s8_min_max_wm_mud_pi(ui, msg);

    case MUIF_MSG_EVENT_PREV:
      if (ui->is_mud)
      {
        if (*value > min)
        {
          (*value)--;
          train_master_send_speed_broadcast(*value);
        }
        return 1;
      }
      return mui_u8g2_s8_min_max_wm_mud_pi(ui, msg);

    default:
      return mui_u8g2_s8_min_max_wm_mud_pi(ui, msg);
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
  MUIF_U8G2_U8_MIN_MAX("DL", &global_max_duty_idx, 0, 4, muif_max_duty_select),
  MUIF_U8G2_U8_MIN_MAX("CN", &global_contrast, 128, 154, muif_contrast_min_max),
  MUIF_BUTTON("CO", setup_ok_btn),
  MUIF_BUTTON("CC", setup_cancel_btn),
  MUIF_RO("TL", show_speed_control_train_list),
  MUIF_U8G2_S8_MIN_MAX("SC", &global_speed_control, -100, 100, muif_speed_control_widget)
};

fds_t fds_data[] = 

MUI_FORM(1)
MUI_STYLE(1)
MUI_LABEL(10, 15, "TRAIN MASTER CONTROL")
MUI_STYLE(0)
MUI_GOTO(10, 35, 7, "Speed Control")
MUI_GOTO(10, 55, 2, "Info 1: General & FPS")
MUI_GOTO(10, 75, 3, "Info 2: Encoder Stats")
MUI_GOTO(10, 95, 5, "Section Status (0-7)")
MUI_GOTO(10, 115, 6, "Section Status (8-15)")
MUI_GOTO(10, 135, 4, "Setup")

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
MUI_LABEL(10, 15, "Setup")
MUI_STYLE(0)
MUI_LABEL(10, 42, "Max Duty Limit:")
MUI_XY("DL", 130, 42)
MUI_LABEL(10, 72, "Contrast (128-154):")
MUI_XY("CN", 130, 72)
MUI_XYAT("CO", 30, 120, 1, " Ok ")
MUI_XYAT("CC", 110, 120, 1, " Cancel ")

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

MUI_FORM(7)
MUI_STYLE(1)
MUI_LABEL(10, 15, "Speed Control")
MUI_STYLE(0)
MUI_XY("TL", 10, 35)
MUI_LABEL(136, 40, "Speed:")
MUI_XY("SC", 185, 40)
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
        max_duty_idx_backup = global_max_duty_idx;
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
