# Schematic & PCB

![Train Controller Schematic and PCB](train_ctrl_sch_pcb.jpg)

# Track Section State Machine (Cooperative State Machine)

By reset / during init phase assign state SECTION_STATE_EMPTY.

Next state calculation happens at the end of ADC sampling and analysis:
 1. New TIM3 cycle starts with the given bridge mode (Probe, Drive, Idle) and triggers ADC sampling
 2. ADC sampling runs: fast CH3 shunt current sampling (128 samples) and slow ADC (varpot, VREFINT)
 3. In Probe and Drive modes, `is_load_seen` is evaluated against `LOAD_THRESHOLD` (300). In Idle mode, ADC current sense is ignored.
 4. Next section state is calculated (see below)

## H-Bridge Modes
  - **Bridge Probe Mode**: Duty = probe_duty (25 ticks). Alternates between Forward (1-0) and Reverse (0-1) load probes each cycle. `is_load_seen` flag is calculated.
  - **Bridge Drive Mode**: Active PWM drive with duty = current_duty in current_direction. `is_load_seen` flag is calculated.
  - **Bridge Idle Mode**: Duty = 0, no probe (both outputs low/Hi-Z Coast). `is_load_seen` flag ignored.

## Constants & Variables
  - `SECTION_STATE_TRANSITION_TIMEOUT = 500`: Timeout waiting for neighbor section to unload (~1 s at 500 Hz).
  - `SECTION_STATE_DRIVE_DEBOUNCE_CNT = 4`: Load removed debounce time (~8 ms at 500 Hz).
  - `section_state_wait_t_or_l_timeout`: Timeout counter for `WAIT_TRANSITION_OR_LOAD`.
  - `section_state_drive_debounce_cnt`: Debounce counter for `DRIVE_DEBOUNCE`.

## States and Transitions

### SECTION_STATE_EMPTY
Mode: Bridge Probe Mode
 - If `!is_load_seen`: stay in `SECTION_STATE_EMPTY`.
 - If `is_load_seen`:
   - Copy `i2c_section_list` to `i2c_prev_section_list` (`i2c_copy_section_list()`).
   - If `find_neighbor_section_ids() != 0`:
     - Assign `section_state_wait_t_or_l_timeout = SECTION_STATE_TRANSITION_TIMEOUT`
     - Set Bridge Idle Mode
     - Goto `SECTION_STATE_WAIT_TRANSITION_OR_LOAD`
   - Else (new train placed on track):
     - Create new `train_id` (`train_max_id++`)
     - Set `current_duty = 0`, `current_direction = varpot_direction`
     - Set `intended_duty = varpot_duty`, `intended_direction = varpot_direction`
     - Trigger varpot state machine ramp
     - Set Bridge Drive Mode
     - Goto `SECTION_STATE_DRIVE`

### SECTION_STATE_WAIT_TRANSITION_OR_LOAD
Mode: Bridge Idle Mode (Hi-Z, non-interfering)
 - If `sec_id = get_unloaded_section_id()` >= 0:
   - Take over `train_id`, `duty`, and `direction` from `i2c_prev_section_list[sec_id]`
   - Set Bridge Drive Mode
   - Goto `SECTION_STATE_DRIVE`
 - Else if `section_state_wait_t_or_l_timeout == 0`:
   - Fallback: create new `train_id`, apply var pot duty/direction
   - Set Bridge Drive Mode
   - Goto `SECTION_STATE_DRIVE`
 - Else:
   - Decrement `section_state_wait_t_or_l_timeout--`
   - Stay in `SECTION_STATE_WAIT_TRANSITION_OR_LOAD`

### SECTION_STATE_DRIVE
Mode: Bridge Drive Mode
 - If `is_load_seen`: stay in `SECTION_STATE_DRIVE`.
 - If `!is_load_seen`:
   - Assign `section_state_drive_debounce_cnt = SECTION_STATE_DRIVE_DEBOUNCE_CNT`
   - Goto `SECTION_STATE_DRIVE_DEBOUNCE`

### SECTION_STATE_DRIVE_DEBOUNCE
Mode: Bridge Drive Mode
 - If `is_load_seen`: goto `SECTION_STATE_DRIVE`.
 - If `section_state_drive_debounce_cnt == 0`:
   - Clear section status (`train_id = 0`, `duty = 0`)
   - Send I2C broadcast (informs neighbor that section has unloaded)
   - Set Bridge Probe Mode
   - Goto `SECTION_STATE_EMPTY`
 - Else:
   - Decrement `section_state_drive_debounce_cnt--`
   - Stay in `SECTION_STATE_DRIVE_DEBOUNCE`


# I2C Message

## Concept

Each section knows the status of all other sections.
Any change in duty or status will be sent out as
a general call to all other sections.

The sections receive the general call and update their internal
section array.

## Payload

```
Start condition
0x00 (general call address, write)
0x80 (a custom event code)
<sender section id> (0..15)
<status> (0=unknown, 1=empty, 2=not moving 4=forward, 5=reverse)
<duty high>
<duty low>
<train id high>
<train id low>
Stop condition
```

## Receiver

The receiver stores the received payload in a section array and updates `train_max_id`:

```
struct i2c_section_struct
{
  uint8_t status;   // 0=unknown, 1=empty, 2=not moving 4=forward, 5=reverse
  uint16_t duty;
  uint16_t train_id;
};
```

The array will be defined as
```
#define I2C_SECTION_CNT 16
struct i2c_section_struct i2c_section_list[I2C_SECTION_CNT];
```

Once the payload is received, then the `<sender section id>` is an
index into `i2c_section_list`, and status, duty, and `train_id` are stored at that position. If received `train_id > train_max_id`, `train_max_id` is updated.

If the `<sender section id>` is larger or equal to `I2C_SECTION_CNT`, 
then the message is ignored.

## Track Transition Topology

```
#define TRANSITIONS_PER_IO_CNT 2
struct section_transition_struct
{
  uint8_t in[TRANSITIONS_PER_IO_CNT];
  uint8_t out[TRANSITIONS_PER_IO_CNT];
};
```

`find_neighbor_section_id()` searches through neighboring section in/out transition lists to resolve train handoffs when entering transition debounce states.

## OLED Display Metrics
- **Line 2 (`N:`)**: Last neighbor section found (`last_neighbor_found`).
- **Line 4 (`0:S:...`)**: Section 0 status, duty, lowest 2 digits of `train_id`, and lowest 3 digits of `section_state_entry_enter_cnt`.
- **Line 5 (`1:S:...`)**: Section 1 status, duty, lowest 2 digits of `train_id`, and lowest 3 digits of `i2c_rx_cnt`.

## PWM Timing

Based on a system core clock ($f_{\text{CPU}}$) of **64 MHz** and TIM3 operating at **500 Hz**:

1. **500 Hz Period Duration**:
   - **Time**: $2\text{ ms} = \mathbf{2,000\ \mu\text{s}}$
   - **Clock Ticks**: $64\text{ MHz} \times 2\text{ ms} = \mathbf{128,000\text{ CPU clock cycles}}$ (HCLK ticks).

2. **ADC Conversion & 128-Sample Sequence Window**:
   - **ADC Clock**: Synchronous $\text{PCLK}/4 = \mathbf{16\text{ MHz}}$ ($1\text{ ADC clock cycle} = 62.5\text{ ns} = 4\text{ CPU clock ticks}$).
   - **Single Conversion**: $1.5\text{ cycles (sampling)} + 12.5\text{ cycles (SAR)} = \mathbf{14\text{ ADC clock cycles}} = \mathbf{0.875\ \mu\text{s}} = \mathbf{56\text{ CPU clock ticks}}$.
   - **Total 128-Sample Window (`ADC_SAMPLE_CNT = 128`)**:
     - **Time**: $128 \times 0.875\ \mu\text{s} = \mathbf{112.0\ \mu\text{s}}$ ($\approx 5.6\%$ of the 2 ms period).
     - **ADC Cycles**: $128 \times 14 = \mathbf{1,792\text{ ADC clock cycles}}$.
     - **CPU Clock Ticks**: $1,792 \times 4 = \mathbf{7,168\text{ CPU clock ticks}}$.

3. **Active Probe Pulse (`current_probe_ticks = 25`)**:
   - **Pulse Duration**: TIM3 probe ticks (default 25 ticks out of 2047 ARR) yield an active pulse of $\approx \mathbf{24.2\ \mu\text{s}}$ ($\approx \mathbf{1,550\text{ CPU clock ticks}}$).
   - **Sampling Overlap**: The active probe pulse ends after the first $\approx \mathbf{27.6\text{ samples}}$. The remaining $\approx 100$ samples are acquired while the bridge returns to Coast (Hi-Z) mode.

4. **Postprocessing Duration**:
   - **Execution**: Triggered immediately upon DMA completion via `DMA1_Channel1_IRQHandler()`.
   - **Time / Ticks**: Takes roughly $\mathbf{200\text{ to} 800\text{ clock cycles}}$ ($\approx \mathbf{3.1\ \mu\text{s} \text{ to} 12.5\ \mu\text{s}}$).

### Cycle Budget & CPU Load Summary (per 128,000 CPU Clocks / 2 ms)

Because the ADC conversions and data transfers run autonomously via hardware DMA (DMA1 Channel 1), the Cortex-M0+ CPU is **not blocked** during sampling:

| Phase | Duration ($\mu\text{s}$) | Clock Cycles | CPU Load / Utilization |
| :--- | :--- | :--- | :--- |
| **1. ADC Sampling (128 samples)** | $112.0\ \mu\text{s}$ | $7,168$ clocks | **0% CPU** (autonomous ADC + DMA transfer) |
| **2. Postprocessing (ISR)** | $3.1\text{--}12.5\ \mu\text{s}$ | $\approx 200\text{--}800$ clocks ($\approx 1,000$) | **< 1% CPU** (active only in `DMA1_Channel1_IRQHandler`) |
| **3. Main Loop & Background Budget** | $\approx 1,875\ \mu\text{s}$ | $\approx 127,000$ clocks | **> 99% CPU Free** (for OLED rendering, I2C, state logic) |


