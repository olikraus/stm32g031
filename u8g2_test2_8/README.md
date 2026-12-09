# STM32G031 U8g2 Test 2

## Pin Connections

- **OLED Display:**
  - SCL: PA2
  - SDA: PA1

- **Varpot:**
  - PA0 (ADC IN0)

- **DRV8876 Motor Driver:**
  - VM: 12V Motor Power Supply
  - GND: Common Ground
  - VREF: Can be open (connected to nSLEEP via 10k resistor)
  - POE (PMODE): PA5 (Low = PH/EN mode)
  - SEP (nSLEEP): PA4 (High = Wake driver)
  - PH (Direction): PA6
  - EN (PWM): PA7 (TIM3_CH2)
  - FUT (nFAULT): PA8 (Input with internal pull-up)
  - CS (IPROPI): Not used / Open

## Board Picture

Inital setup for the STM32G0:

![stm32g031_test2_board.jpg](stm32g031_test2_board.jpg)

Full test with DRV8876, OLED and DC-motor
![stm32g031_drv8876_prototype.jpg](stm32g031_drv8876_prototype.jpg)
