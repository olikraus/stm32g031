# Train Master Controller Specification

## 1. Overview
The **Train Master Controller** is a centralized control unit built on the STM32G031 microcontroller. It acts as the master node for the model railway layout, interfacing with the user via a rotary encoder and an LCD display, and communicating with the distributed section controllers (`train_ctrl`) via I2C.

## 2. Shared Layout Configuration (`common/track_layout.h`)
To ensure consistency across the entire model railway system, all track section structures, transition topology, and I2C protocol data structures will be centralized into a shared configuration file (`common/track_layout.h`). Both `train_ctrl` (section controllers) and `train_master` (central controller) will include this file to:
- Define `I2C_SECTION_CNT` and section IDs.
- Define `struct section_transition_struct section_transition_list[]` for layout topology.
- Define shared I2C communication packet structures (`i2c_section_struct`, `i2c_tx_section_struct`).

## 3. Hardware Pinout & Peripherals

### 3.1 Rotary Encoder (TIM1 Encoder Mode)
- **Inputs:** Connected to pins **PA8** and **PA7**.
- **Peripheral:** TIM1 (Advanced Control Timer) configured in Quadrature Encoder Interface mode.
- **Mapping Note:** PA8 provides `TIM1_CH1` (TI1), and PA7 can be mapped via timer input selection (`TIM1_TI2SEL`) or alternate function mapping as `TIM1_CH2` (TI2) to support hardware-based quadrature decoding.

### 3.2 U8g2 Monochrome LCD Display (SPI Mode)
- **Interface:** Software/Hardware SPI (non-DMA mode, adapted from the reference STM32L031 `u8x8cb.c` driver).
- **Pin Assignment:**
  - **PA0:** Register Select / Data-Command (`DC` / `A0`)
  - **PA1:** SPI Data (`MOSI` / `SDA`)
  - **PA2:** SPI Clock (`SCK`)
  - **PA3:** Chip Select (`CS`)
  - *(Additional pins such as Reset can be assigned as needed, e.g., PA4).*

### 3.3 I2C Communication Interface
- **Role:** Master / Passive Listener & Command Sender.
- **Functionality:**
  - Communicates with sibling `train_ctrl` section controllers over I2C.
  - Listens to broadcast messages from section controllers to maintain a real-time global state map of all track sections using the shared layout definitions.
  - Sends master control commands (speed, direction, switch toggles) to individual section controllers.

## 4. Software Architecture & State Machine
- **Main Loop / RTOS:** Non-blocking event loop driven by timer interrupts and I2C event/interrupt callbacks.
- **Encoder Handler:** Reads `TIM1->CNT` to process user input (speed adjustment, menu navigation, selection).
- **Display Driver (U8g2):** Renders system status, active train speeds, section occupancies, and UI menus on the LCD.
- **I2C Listener:** Background ISR or polling handler capturing broadcast frames from section controllers and updating the global layout state structure.
