# AI Agent Project Guide — `stm32g031`

## Target Hardware
- **Bare-metal CMSIS C** (no STM32Cube HAL / LL).
- Target MCUs in this repository:
  - **STM32G031J6** (8-pin SO8N, 32 KB Flash, 8 KB SRAM) — `_6` examples
  - **STM32G030J6** (8-pin SO8N, 32 KB Flash, 8 KB SRAM; **no TIM2, no LPTIM1/2, no LPUART1**) — `_6` examples
  - **STM32G031F8P6** (20-pin TSSOP20, 64 KB Flash, 8 KB SRAM) — `_8` examples
  - **WeAct STM32G031 Core Board** (20-pin header breakout) — e.g. `u8g2_test2_8/`
- Do **not** use peripherals from larger STM32G0x1 parts (`DAC`, `COMP`, `TIM4`, `TIM6/7`, `TIM15`, `USB`, `UCPD`, `FDCAN`, `RNG`, `AES`, `CRS`, `I2C3`, `SPI3`, `USART3–6`).

## Documentation & Truth Sources
1. **Register & bit definitions:** Always verify exact struct members, bit masks, and IRQn names in `sys/stm32g031xx.h` or `sys/stm32g030xx.h`.
2. **Prepared Datasheets & Reference Manual (Markdown):**
   - Start at `/home/kraus/doc/stm32g0/ai/md/INDEX.md`
   - Curated quick references:
     - `/home/kraus/doc/stm32g0/ai/md/quick_ref/stm32g031_g030_summary.md`
     - `/home/kraus/doc/stm32g0/ai/md/quick_ref/pinout_and_af.md`
     - `/home/kraus/doc/stm32g0/ai/md/quick_ref/dmamux_and_exti.md`
   - Chapter-split DS12992 & RM0444 files: `/home/kraus/doc/stm32g0/ai/md/ds/` and `/home/kraus/doc/stm32g0/ai/md/rm/`
   - TI DRV8876 motor driver datasheet (for `u8g2_test2_8/`): `/home/kraus/doc/stm32g0/ai/md/drv8876.md`

## Build & Flashing Notes
- Use `LDLIBS:=--specs=nano.specs` (avoid `nosys.specs`) and `ARFLAGS=rvU`.
- Ensure `-DUSER_VECT_TAB_ADDRESS` is set (or `SCB->VTOR = FLASH_BASE`) when launching via USART bootloader `go` command so interrupts work.
