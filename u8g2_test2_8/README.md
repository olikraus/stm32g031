# STM32G031 WeAct Board & DRV8876 Motor Controller (`u8g2_test2_8`)

This project implements a closed-display DC motor controller using an **STM32G031 WeAct Core Board**, a **DRV8876 H-bridge motor driver breakout**, an **SSD1306 128×64 I2C OLED display** (`u8g2`), and a **speed/direction potentiometer**.

---

## 1. System Connection Schematic

![WeAct and DRV8876 System Schematic](stm32g0_drv8876_system.png)

*(Vector SVG version: [stm32g0_drv8876_system.svg](stm32g0_drv8876_system.svg))*

---

## 2. Peripheral & Signal Allocation

To avoid TSSOP20 pin restrictions (such as conflicts on `PA13/SWDIO`), the WeAct board layout places the DRV8876 breakout directly adjacent to the right-side header pins (`PA4`–`PA8`).

### Active Firmware Connections (`u8g2_test2_8.c` & `u8x8cb.c`)

1. **Potentiometer (Varpot — Speed & Direction):**
   - Wiper connected to **PA0** (`ADC1_IN0`), outer terminals to **+3.3 V** and **GND**.

2. **OLED Display (SSD1306 128×64, Software I2C):**
   - **SDA:** **PA1** (software I2C in `u8x8cb.c`)
   - **SCL:** **PA2** (software I2C in `u8x8cb.c`)

3. **DRV8876 Motor Driver (IN1/IN2 PWM Mode):**
   - **VM (Pins 1, 14):** **+12 V** motor power supply (do not connect to 5 V).
   - **GND (Pins 2, 13):** Common ground (`0 V`).
   - **VREF (Pin 7):** **+3.3 V** (or left open — tied to `nSLEEP` via on-board 10 kΩ resistor).
   - **PA7 (WeAct Pin 16) -> EN / IN1 (Pin 3):** `TIM3_CH2` (AF1) PWM / forced output.
   - **PA6 (WeAct Pin 15) -> PH / IN2 (Pin 4):** `TIM3_CH1` (AF1) PWM / forced output.
   - **PA5 (WeAct Pin 14) -> POE / PMODE (Pin 5):** GPIO output, driven **High** (`IN1/IN2` mode).
   - **PA4 (WeAct Pin 13) -> SEP / nSLEEP (Pin 6):** GPIO output, driven **High** (wake driver).
   - **PA8 (WeAct Pin 17) -> FUT / nFAULT (Pin 9):** GPIO input with internal pull-up (open-drain fault).
   - **PA3 (WeAct Pin 10) <- CS / IPROPI (Pin 8):** `ADC1_IN3` analog current sense input ($U = 0.001 \times I_{\text{out}} \times 2.49\ \text{k}\Omega$).

---

## 3. DRV8876 Breakout Board Pin Mapping

| Board Pin # | Silkscreen Label | DRV8876 IC Signal | Function & Abbreviation Meaning | System Connection |
|:---:|:---|:---|:---|:---|
| **1** | **VM** | VM | Motor power supply | **+12 V** |
| **2** | **GND** | GND / PGND | Common ground | **0 V (GND)** |
| **3** | **EN** | EN / IN1 | Enable / IN1 input | **PA7** (`TIM3_CH2`) |
| **4** | **PH** | PH / IN2 | Phase / IN2 input | **PA6** (`TIM3_CH1`) |
| **5** | **POE** | PMODE | Mode select (**P**m**O**d**E**) | **PA5** (High = IN1/IN2 PWM mode) |
| **6** | **SEP** | nSLEEP | Sleep control (**S**l**E**e**P**) | **PA4** (High = Wake driver) |
| **7** | **VREF** | VREF | Current regulation reference | **+3.3 V** (or open, 10 kΩ to `nSLEEP`) |
| **8** | **CS** | IPROPI | Current sense output | **PA3** (`ADC1_IN3`) |
| **9** | **FUT** | nFAULT | Fault output (**F**a**U**l**T**, open-drain) | **PA8** (Input with pull-up) |
| **10** | **IOE** | IMODE | Current mode (**I**m**O**d**E**) | **Open** (pre-set by on-board 20 kΩ) |
| **11** | **OUT1** | OUT1 | H-Bridge Motor Terminal 1 | **DC Motor Terminal 1** |
| **12** | **OUT2** | OUT2 | H-Bridge Motor Terminal 2 | **DC Motor Terminal 2** |
| **13** | **GND** | GND / PGND | Common ground | **0 V (GND)** |
| **14** | **VM** | VM | Motor power supply | **+12 V** (tied to Pin 1) |

---

## 4. STM32G031 WeAct Core Board Pinout (20 Pins)

The WeAct Studio STM32G0xx/C0xx Core Board exposes two 10-pin headers:

| Pin # | Signal / Label | Description | Assignment in This Project |
|:---:|:---|:---|:---|
| **1** | **B7** | GPIOB Pin 7 | — |
| **2** | **C14** | GPIOC Pin 14 (`OSC32_IN`) | — |
| **3** | **C15** | GPIOC Pin 15 (`OSC32_OUT`) | — |
| **4** | **3V3** | 3.3 V Regulator Output / Supply | +3.3 V (Varpot, OLED, VREF) |
| **5** | **GND** | Ground | Common GND |
| **6** | **NRST** | Reset | — |
| **7** | **A0** | GPIOA Pin 0 (`ADC1_IN0`) | **Varpot wiper** |
| **8** | **A1** | GPIOA Pin 1 (`ADC1_IN1` / `I2C1_SDA`) | **OLED SDA** (SW I2C) |
| **9** | **A2** | GPIOA Pin 2 (`ADC1_IN2` / `I2C1_SCL`) | **OLED SCL** (SW I2C) |
| **10** | **A3** | GPIOA Pin 3 (`ADC1_IN3`) | **DRV8876 CS (`IPROPI`)** |
| **11** | **GND** | Ground | Common GND |
| **12** | **5V** | 5 V Input / USB Power | +5 V |
| **13** | **A4** | GPIOA Pin 4 (`ADC1_IN4`) *(no DAC on G031)* | **DRV8876 SEP (`nSLEEP`)** |
| **14** | **A5** | GPIOA Pin 5 (`ADC1_IN5`) | **DRV8876 POE (`PMODE`)** |
| **15** | **A6** | GPIOA Pin 6 (`TIM3_CH1` / `ADC1_IN6`) | **DRV8876 PH / IN2** |
| **16** | **A7** | GPIOA Pin 7 (`TIM3_CH2` / `ADC1_IN7`) | **DRV8876 EN / IN1** |
| **17** | **A8** | GPIOA Pin 8 (`TIM1_CH1`) | **DRV8876 FUT (`nFAULT`)** |
| **18** | **A11** | GPIOA Pin 11 (`USART1_CTS` / `PA9` remap) | — |
| **19** | **A12** | GPIOA Pin 12 (`PA10` remap) | — |
| **20** | **B6** | GPIOB Pin 6 (`I2C1_SCL` / `USART1_TX`) | — |

---

## 5. DRV8876 IN1/IN2 Mode Truth Table

| State | Indicator | IN1 (`PA7` / `TIM3_CH2`) | IN2 (`PA6` / `TIM3_CH1`) | Description |
| :--- | :---: | :---: | :---: | :--- |
| **Coast (`C`)** | `C` | `0` (or short 10-tick probe pulse at UEV) | `0` (or short 10-tick probe pulse at UEV) | High-Z (Outputs floating; probe pulse briefly brakes/samples at UEV) |
| **Reverse (`R`)** | `R` | PWM Mode 2 (`OC2M = 7`) | `1` (Forced active, `OC1M = 5`) | Reverse motor rotation |
| **Forward (`F`)** | `F` | `1` (Forced active, `OC2M = 5`) | PWM Mode 2 (`OC1M = 7`) | Forward motor rotation |
| **Break (`B`)** | `B` | `1` (`OC2M = 5`) | `1` (`OC1M = 5`) | Low-side slow decay (Braking) |

---

## 6. TIM3 & ADC/DMA Configuration Summary

- **System Clock:** 64 MHz (`set_64mhz_sysclk()`).
- **TIM3 PWM (`tim3_init(500)`):** **500 Hz** (`TIM3_BIT_CNT = 11`, `TIM3_ARR = 2047`).
- **TIM3 Master Trigger:** `MMS = 010` generates `TRGO` on Update Event (UEV) to trigger ADC bursts.
- **TIM3 Channels:** `TIM3_CH1` (`PA6`) and `TIM3_CH2` (`PA7`) switch dynamically via `TIM3->CCMR1` (`OCxM = 5` forced high, `6` PWM Mode 1, `7` PWM Mode 2).
- **Two-Phase ADC + DMA1 Channel 1 (`DMAMUX1_Channel0` ID 5):**
  1. **Phase A (Fast Current Waveform):** Triggered by `TRG3` (`TIM3_TRGO` rising edge), samples `PA3` (`ADC1_IN3`, 12.5 ADC cycles) continuously for **128 samples** into `adc_sample_array`, then copies to `display_sample_array` and computes `sample_min` / `sample_max` for the OLED waveform.
  2. **Phase B (Slow Inputs):** Software-triggered single scan of `PA0` (`ADC1_IN0`, Varpot) and `CH13` (`VREFINT`), 39.5 ADC cycles. `varpot` is smoothed with an 8-bit low-pass filter (`p = 11`), `refint` is used to compute supply voltage `V`, then Phase A is re-armed.

---

## 7. Potentiometer Behavior (5 Areas)

Configured via `VAR_POT_ZERO_RANGE = 10` (±5%) and `VAR_POT_SLEEP_RANGE = 6` (±3%):

- **Area 1 (0% to ~45%):** Reverse (`R`), duty maps from 100% down to 0%.
- **Area 2 (~45% to ~47%):** Break (`B`), duty = 0.
- **Area 3 (~47% to ~53%):** Coast with Probe (`C`), duty = 0 (`drv8876_set_coast_probe(10)`).
- **Area 4 (~53% to ~55%):** Break (`B`), duty = 0.
- **Area 5 (~55% to 100%):** Forward (`F`), duty maps from 0% up to 100%.

---

## 8. Board Pictures

Initial setup for the STM32G0:

![stm32g031_test2_board.jpg](stm32g031_test2_board.jpg)

Full test with DRV8876, OLED and DC-motor:

![stm32g031_drv8876_prototype.jpg](stm32g031_drv8876_prototype.jpg)

Cleanup and rebuild:

![stm32g031_test2_board2.jpg](stm32g031_test2_board2.jpg)
