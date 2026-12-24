# Train Master Controller Specification

## 1. Overview
The **Train Master Controller** is a centralized control unit built on the STM32G031 microcontroller (mounted on the WeAct Studio Core Board). It acts as the master node for the model railway layout, interfacing with the user via a rotary encoder and an LCD display, and communicating with the distributed section controllers (`train_ctrl`) via I2C.

## 2. STM32G031 WeAct Breakout Board Pinout (20 Pins)

The WeAct Studio STM32G0xx/C0xx Core Board (48-pin LQFP package) provides a robust pinout across two 10-pin rows:

| Pin # | Signal / Label | Description |
|:---:|:---|:---|
| **1** | **B7** | GPIOB Pin 7 (I2C1_SDA) |
| **2** | **C14** | GPIOC Pin 14 (OSC32_IN) |
| **3** | **C15** | GPIOC Pin 15 (OSC32_OUT) |
| **4** | **3V3** | 3.3V Regulator Output / Supply |
| **5** | **GND** | Ground |
| **6** | **NRST** | Reset |
| **7** | **A0** | GPIOA Pin 0 (Data/Command `DC` for LCD) |
| **8** | **A1** | GPIOA Pin 1 (SPI Clock `SCK`) |
| **9** | **A2** | GPIOA Pin 2 (SPI Data `MOSI` / `SDA`) |
| **10** | **A3** | GPIOA Pin 3 (Chip Select `CS`) |
| **11** | **GND** | Ground |
| **12** | **5V** | 5V Input / USB Power |
| **13** | **A4** | GPIOA Pin 4 (Unconnected / Free GPIO) |
| **14** | **A5** | GPIOA Pin 5 (1 kHz Heartbeat Output) |
| **15** | **A6** | GPIOA Pin 6 (Rotary Encoder Pushbutton `ENC_SW`) |
| **16** | **A7** | GPIOA Pin 7 (Rotary Encoder DT `ENC_B`) |
| **17** | **A8** | GPIOA Pin 8 (Rotary Encoder CLK `ENC_A`) |
| **18** | **A11** | GPIOA Pin 11 (USART1_CTS / USB_DM) |
| **19** | **A12** | GPIOA Pin 12 (USB_DP) |
| **20** | **B6** | GPIOB Pin 6 (I2C1_SCL / USART1_TX) |

## 3. Shared Layout Configuration (`common/track_layout.h`)
To ensure consistency across the entire model railway system, all track section structures, transition topology, and I2C protocol data structures will be centralized into a shared configuration file (`common/track_layout.h`). Both `train_ctrl` (section controllers) and `train_master` (central controller) will include this file to:
- Define `I2C_SECTION_CNT` and section IDs.
- Define `struct section_transition_struct section_transition_list[]` for layout topology.
- Define shared I2C communication packet structures (`i2c_section_struct`, `i2c_tx_section_struct`).

## 4. Hardware Pinout & Peripherals

### 4.1 Rotary Encoder & Pushbutton (KY-040)
- **Quadrature Inputs:** Connected to pins **PA8** (CLK) and **PA7** (DT).
- **Pushbutton:** Connected to pin **PA6** (`ENC_SW`).
- **Peripheral:** TIM1 (Advanced Control Timer) configured in Quadrature Encoder Interface mode.

### 4.2 U8g2 Monochrome LCD Display (SPI Mode)
- **Interface:** Hardware SPI (`SPI1`, non-DMA mode).
- **Pin Assignment:**
  - **PA0:** Register Select / Data-Command (`DC` / `A0`)
  - **PA1:** SPI Clock (`SCK`)
  - **PA2:** SPI Data (`MOSI` / `SDA`)
  - **PA3:** Chip Select (`CS`)
  - **PA4:** Unconnected (LCD `RES` tied to +3.3V)
  - **LEDA:** Backlight via 10 Ω resistor to +5V.

### 4.3 System Diagnostics & Heartbeat
- **PA5:** 1 kHz square wave heartbeat output driven by SysTick timer interrupt.

### 4.4 I2C Communication Interface
- **Role:** Master / Passive Listener & Command Sender.
- **Functionality:**
  - Communicates with sibling `train_ctrl` section controllers over I2C (PB6 for SCL, PB7 for SDA).
  - Listens to broadcast messages from section controllers to maintain a real-time global state map of all track sections.

## 5. Software Architecture & State Machine
- **Main Loop:** Non-blocking event loop driven by timer interrupts and I2C event callbacks.
- **Encoder Handler:** Reads `TIM1->CNT` to process user input and polls `PA6` for pushbutton state.
- **Display Driver (U8g2):** Renders system status, train speeds, and layout state on the LCD.
- **I2C Listener:** Background ISR capturing broadcast frames from section controllers.
