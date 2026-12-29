# Schematic & PCB

![Train Controller Schematic and PCB](train_ctrl_sch_pcb.jpg)

# Track Section State Machine

By reset / during init phase assign state SECTION_STATE_EMPTY and set D to zero.

Next state calculation shall happen at the end of ADC sampling and analysis, exact
sequence is:
 1. New TIM3 cycle starts with the given mode and triggers ADC sampling
 2. ADC sampling happens, including sampling of var pot and refint
 3. ADC sampling analysis, depending on the current mode, T&L, T or L are derived
 4. Next section state is calculated (see below)

"PREPARE" states are required to update the input variables accordingly (however they might be redundant)

## Inputs

 - "is_transition_seen": T (boolean, values 0 and 1)
 - "is_load_seen": L (boolean, values 0 and 1)

## Internal Counter

 - dbounce_cnt: D (uint16_t)

## Constants

 - transition debounce time, TDT = 6 (TIM3 cycles)
 - load removed debounce time, LDT = 70 (TIM3 cycles)
 - not-empty debounce time, NEDT = 16 (TIM3 cycles)

## Output

TIM3 modes:
  - "Coast with transition and load probe": Updates inputs T and L
  - "Coast with transition probe": Updates input T
  - "Drive": Updates input L, includes full stop mode, forward and reverse
  

  
 

## SECTION_STATE_EMPTY

TIM3 mode: "Coast with transition and load probe"
 
 - if T==1, goto SECTION_STATE_TRANSITION_WAIT, change TIM3 mode to "Coast with transition probe"
 - if L == 1 && T == 0, goto SECTION_STATE_NOT_EMPTY_DEBOUNCE, assign NEDT to D, keep TIM3 mode "Coast with transition and load probe"
 - if T==0 && L==0, stay in same state

## SECTION_STATE_TRANSITION_WAIT
 
TIM3 must be in "Coast with transition probe" mode
 
 - if T==0, goto SECTION_STATE_TRANSITION_DEBOUNCE, assign TDT to D
 - if T==1, stay in same state

##  SECTION_STATE_TRANSITION_DEBOUNCE

TIM3 must be in "Coast with transition probe" mode

 - if T==1, goto SECTION_STATE_TRANSITION_WAIT
 - if T==0 && D > 0, stay in same state, decrement D
 - if T==0 && D==0, perform neighbor train ID takeover (`find_neighbor_section_id()`) or fallback create new train ID (`train_max_id++; train_id = train_max_id`), goto SECTION_STATE_PREPARE_DRIVE, change TIM3 mode to "Drive"

## SECTION_STATE_NOT_EMPTY_DEBOUNCE

TIM3 must be in "Coast with transition probe" mode

 - if T==1, goto SECTION_STATE_TRANSITION_WAIT
 - if T==0 && D > 0, stay in same state, decrement D
 - if T==0 && D==0, create new train ID (`train_max_id++; train_id = train_max_id`), goto SECTION_STATE_PREPARE_DRIVE, change TIM3 mode to "Drive"

## SECTION_STATE_PREPARE_DRIVE

TIM3 must be in "Drive" mode.

Without condition, goto SECTION_STATE_DRIVE.

## SECTION_STATE_DRIVE

TIM3 must be in "Drive" mode.

 - if L == 1 stay in same state
 - if L == 0, goto SECTION_STATE_DRIVE_DEBOUNCE, assign LDT to D
 
## SECTION_STATE_DRIVE_DEBOUNCE
 
TIM3 must be in "Drive" mode.

 - if L==1, goto SECTION_STATE_DRIVE
 - if L==0 && D > 0, stay in same state, decrement D
 - if L==0 && D==0, goto SECTION_STATE_PREPARE_EMPTY, set TIM3 mode: "Coast with transition and load probe"
 
## SECTION_STATE_PREPARE_EMPTY

TIM3 must be in "Coast with transition and load probe" mode.

Without condition, goto SECTION_STATE_EMPTY. Increments `section_state_entry_enter_cnt`.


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


