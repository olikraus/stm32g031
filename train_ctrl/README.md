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

 - transition debounce time, TDT = 4 (TIM3 cycles)
 - load removed debounce time, LDT = 4 (TIM3 cycles)

## Output

TIM3 modes:
  - "Coast with transition and load probe": Updates inputs T and L
  - "Coast with transition probe": Updates input T
  - "Drive": Updates input L, includes full stop mode, forward and reverse
  

  
 

## SECTION_STATE_EMPTY

TIM3 mode: "Coast with transition and load probe"
 
 - if T==1, goto SECTION_STATE_TRANSITION_WAIT, change TIM3 mode to "Coast with transition probe"
 - if L ==1 && T==0, goto SECTION_STATE_PREPARE_DRIVE, change TIM3 mode to "Drive"
 - if T==0 && L==0, stay in same state

## SECTION_STATE_TRANSITION_WAIT
 
TIM3 must be in "Coast with transition probe" mode
 
 - if T==0, goto SECTION_STATE_TRANSITION_DEBOUNCE, assign TDT to D
 - if T==1, stay in same state

##  SECTION_STATE_TRANSITION_DEBOUNCE

TIM3 must be in "Coast with transition probe" mode

 - if T==1, goto SECTION_STATE_TRANSITION_WAIT
 - if T==0 && D > 0, stay in same state, decrement D
 - if T==0 && D==0, goto SECTION_STATE_PREPARE_DRIVE, change TIM3 mode to "Drive"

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

Without condition, goto SECTION_STATE_EMPTY.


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

## Transmitter

The transmitter sends the data from the below `i2c_tx_section_struct`
data structure, prefixed by its own `section_id` (assigned from the global `device_id` variable) and `train_id`.

```
struct i2c_tx_section_struct
{
  uint8_t address;    // 0x00 for general call
  uint8_t section_id; // value from the global device_id variable
  uint8_t status;     // 0=unknown, 1=empty, 2=not moving 4=forward, 5=reverse
  uint16_t duty;
  uint16_t train_id;
};
```


The transmitter will use two buffers for this:


```
struct i2c_tx_section_struct i2c_tx_send;
uint8_t is_i2c_tx_send_active;
struct i2c_tx_section_struct i2c_tx_queue;
uint8_t is_i2c_tx_queue_filled;
```

1. i2c_store_section_status is called for local section
2. disallow interrupts (allow atomic operation)
3. i2c_tx_queue is updated with new data
4. is_i2c_tx_queue_filled is set to 1  // it is ok, if the tx_queue already contains data
5. allow interrupts
6. in tx irq, if is_i2c_tx_send_active is not active, 
7. copy i2c_tx_queue to i2c_tx_send
8. set is_i2c_tx_send_active, clear is_i2c_tx_queue_filled
9. start i2c irq based general call transmission of i2c_tx_send 
10. handle any errors / arbitration loss in the irq, retry as long until the payload is transmitted

# Track Topology

Each section defines its track connectivity using `section_transition_struct`:

```c
#define TRANSITIONS_PER_IO_CNT 2
struct section_transition_struct
{
  uint8_t in[TRANSITIONS_PER_IO_CNT];
  uint8_t out[TRANSITIONS_PER_IO_CNT];
};
```

- **Transition ID 0** is reserved and used as an illegal / no transition marker.
- The `out` port of a section transition is used by a train moving in forward mode.
- Transition matching allows a section entering a transition wait (`SECTION_STATE_EMPTY` -> `SECTION_STATE_TRANSITION_WAIT`) to discover which neighboring section a train is coming from by matching local `in` transitions against neighboring `out` transitions (`tin == tout`). If a neighboring active section has a valid `train_id`, it is inherited. If no neighbor train ID is found, a new train ID is created (`train_max_id++; train_id = train_max_id;`).
- When a train is placed directly onto a section without a transition (`SECTION_STATE_EMPTY` -> `SECTION_STATE_PREPARE_DRIVE`), a new train ID is created.
- When a section returns to empty (`SECTION_STATE_DRIVE_DEBOUNCE` -> `SECTION_STATE_PREPARE_EMPTY`), `train_id` is cleared to `0`.





