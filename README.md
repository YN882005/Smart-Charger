# Smart Charger Firmware

Bare-metal AVR-C firmware for an ATmega328P-PU battery charger and discharger.
The default build operates two single-cell channels: CH1 for Li-ion and CH2 for
LiFePO4. The design also contains pin and chemistry descriptors for CH3 and CH4,
but those channels are not enabled in the default firmware configuration.

The firmware measures voltage and current with INA233 monitors, controls
charge/discharge MOSFETs, presents status and menus on an SSD1306 OLED, and
accepts input from an HW-040 rotary encoder. Audio feedback is provided by a
piezo buzzer driven from Timer2 overflow.

> **Safety:** This firmware can energize a connected cell. Verify the board,
> supply, shunt value, gate polarity, component ratings, cell chemistry, and
> protection hardware before use. The firmware does not measure cell
> temperature. Do not use it as a substitute for a properly designed and
> validated battery-management system.

## Default hardware and configuration

| Function | MCU pin/address | Default configuration |
|---|---|---|
| TWI SDA / SCL | PC4 / PC5 | INA233 monitors and OLED |
| OLED | I2C `0x3C` | SSD1306, 128x64 |
| CH1 monitor | I2C `0x40` | Li-ion, INA233 U6 |
| CH2 monitor | I2C `0x45` | LiFePO4, INA233 U7 |
| CH3 / CH4 monitors | I2C `0x41` / `0x44` | Expansion descriptors; inactive by default |
| CH1 / CH2 charge | PB1 / PB2 | Active-low P-MOSFET gates |
| CH1 / CH2 discharge | PB0 / PB5 | Active-high N-MOSFET gates |
| CH3 / CH4 charge | PB3 / PD3 | Expansion PWM pins |
| CH3 / CH4 discharge | PB4 / PC0 | Expansion gate pins |
| Rotary encoder | PC1 / PC2 / PC3 | CLK, DT, active-low switch |
| Shared INA233 alert | PD5 | Active-low input |
| Buzzer | PD4 | Software-generated tones |

The documented power stage uses a nominal 5 V input, 33.3 mOhm current shunt,
100 uH inductor, SS24 diode, and 10 uF output capacitor per channel. The
discharge load is nominally 11.75 ohms per channel. Confirm these values against
the assembled hardware; the firmware calibration and limits assume them.

The default chemistry thresholds are:

| Chemistry | Full-charge target | Storage target | Minimum discharge cutoff | Trickle entry / exit |
|---|---:|---:|---:|---:|
| CH1 Li-ion | 4.20 V | 3.80 V | 3.00 V | 2.80 V / 3.00 V |
| CH2 LiFePO4 | 3.65 V | 3.30 V | 2.50 V | 2.30 V / 2.50 V |

The corresponding voltage-to-SoC lookup tables and default capacity estimates
are configured in `include/config.h`. Defaults are 2500 mAh for Li-ion and
1500 mAh for LiFePO4; a completed capacity test supplies a measured capacity
for subsequent charge estimates. SoC is an estimate, not a calibrated fuel
gauge: cell condition, temperature, actual capacity, load, and voltage
relaxation affect its accuracy.

## Telemetry and scheduler

At startup the firmware pre-latches charge gates OFF and discharge gates OFF,
initializes the peripherals, and configures the INA233 devices. The INA233
calibration register is set to `0x0C03` for the nominal 33.3 mOhm shunt and
verified before a device is considered ready. Bus voltage is scaled at
1.25 mV/bit and current at 50 uA/bit. Averaged continuous voltage/current
conversions are configured to reject switching ripple.

The cooperative main loop uses a 1 ms system timebase. It refreshes telemetry
and runs charge control every 20 ms, updates current averages and SoC every
50 ms, and refreshes the UI every 100 ms. OLED writes are sent in small
non-blocking chunks. The TWI bus runs at approximately 388 kHz. The ATmega328P's
internal 500 ms watchdog is serviced by the main loop and resets the MCU if the
loop stops servicing it. This is a firmware-reset mechanism, not an independent
hardware disconnect or battery-protection circuit.

The TWI driver uses bounded timeouts on every bus wait. If a device does not
respond, a non-blocking open-drain clock-stretching recovery (up to 9 SCL edges
on PC4/PC5, one edge per main-loop pass) is started, the bus is rearmed with a
STOP, and TWI is re-initialized. During recovery `twi_start()` returns
`TWI_ERR_BUSY` immediately; all I2C-dependent control loops are held at PWM=0
until the bus recovers.

The default CH1/CH2 charge outputs use Timer1 9-bit Fast PWM at 28.8 kHz exact
(ICR1 TOP = 511) with 3-bit dithering for finer effective duty resolution; the
maximum duty is limited to 500/512 (~97.7%). Timer2 is configured for 8-bit Fast
PWM at 57.6 kHz, but its overflow interrupt is shared with the buzzer when the
default two channels are active; the buzzer uses the TIMER2_OVF_vect ISR to
toggle PD4. CH3/CH4 are therefore expansion mappings, not enabled outputs in the
default build; enabling them requires reviewing timer ownership and the hardware.

## Charging

Select a current from 100 mA to 1200 mA in 100 mA steps (500 mA default). The
controller uses current and voltage feedback with a soft start and transitions
through:

1. **Trickle:** limits current to 100 mA for cells below the chemistry-specific
   trickle-entry voltage. Charging returns to normal control at the trickle-exit
   voltage; a 30-minute trickle timeout faults the channel.
2. **Constant current (CC):** regulates toward the selected current. A dual-loop
   PI controller (CC/CV min-selector) runs every 20 ms with anti-windup and
   bumpless transfer. Setpoint slew is limited to 500 mA/s.
3. **Constant voltage (CV):** regulates at the chemistry full-charge target
   (with optional IR compensation so CC holds until the cell itself reaches
   target). Periodic zero-PWM voltage probes estimate path resistance to reduce
   premature CV transitions caused by wiring and cell resistance. The CV phase
   has a 45-minute maximum; a slow taper that exceeds it forces completion.
4. **Limited:** if the converter remains saturated while measured current falls
   short, the current target is lowered in 50 mA steps (ratchet-down). If the
   converter later tracks without saturating, the cap is released upward in
   50 mA steps after 5 seconds.

Charge completion requires at least 5 seconds of runtime, CV control, and
measured current at or below `max(50 mA, 5% of the selected current)` for
3 seconds. On completion the channel is switched off and the UI reports 100%.
During charging, the displayed SoC combines its starting voltage-table estimate
with accumulated charging current and configured/measured capacity; voltage,
capacity, and current-sensor errors affect the result.

## Discharging

Discharge uses the channel's active-high N-MOSFET and fixed resistive load.
The menu offers 12 circular cutoff choices in 100 mV steps, including
`Discharge to Max` (the chemistry minimum cutoff). The firmware turns the load
off at cutoff and checks the relaxed voltage after 300 ms before deciding to
finish or resume. A lower hard floor also forces a rest check. Charge and
discharge outputs use a shared interlock and 6 ms dead time when changing mode.

## Storage conditioning

Storage mode waits 200 ms with both power paths off, then compares the cell
voltage with the chemistry's storage target. It finishes inside a +/-20 mV
deadband, charges below the band at the selected current, or discharges above
the band. The relevant charge/discharge completion rules still apply.

## Capacity measurement

The capacity test is a user-facing two-stage feature:

1. **Stage 1 — Pre-discharge:** discharge to the chemistry's minimum cutoff
   (Li-ion: 2.80 V; LiFePO4: 2.50 V), then leave the cell unloaded for 2 seconds
   for OCV relaxation.
2. **Stage 2 — Charge:** reset the INA233 energy accumulator (`CLEAR_EIN`) and
   cycle timer, then charge at the selected current until normal full-charge
   termination.

The result screen reports stage, elapsed charging time, accumulated energy, and
measured mAh. Current is integrated for capacity, while the INA233 `READ_EIN`
accumulator supplies energy samples (polled every 1 s to avoid 24-bit rollover).
The result screen is available from the dashboard while the capacity result is
enabled; press the encoder to dismiss a completed result.

## OLED and encoder

The split dashboard shows CH1 and CH2 status, animated battery icons, voltage
or charging current, estimated SoC, and cycle time. Status badges include
`CHG`, `TRK`, `LIM`, `DSG`, `STR`, `CAP`, `IDLE`, `DONE`, and fault/disconnect
indicators.

Use the encoder to choose a channel, select **Charge**, **Discharge**,
**Storage**, **Capacity Test**, or **Stop / Idle**, and adjust the corresponding
current or cutoff. The switch is debounced for 25 ms. A second press within
300 ms is recognized as a double press and returns to the dashboard without
stopping an active operation. Mode settings are held in RAM and reset to
defaults after a restart.

## Buzzer audio feedback

A piezo buzzer on PD4 is driven by software-generated tones via the Timer2
overflow interrupt (TIMER2_OVF_vect). The firmware plays short melodies for
startup, mode start, battery inserted, and charge completion. A manual stop
from the UI cancels any in-progress melody silently. The buzzer is latched LOW
at safe boot and is not used as an independent safety alarm.

## Safety protections and fault handling

These are firmware protections based on INA233 readings; they are not
independent hardware protection. The firmware pre-latches the charge outputs
OFF and discharge outputs OFF at startup and enforces a 6 ms interlock dead
time when changing between charge and discharge. The implemented voltage and
current behavior is:

| Protection | Firmware behavior |
|---|---|
| **Watchdog** | The ATmega328P internal watchdog has a 500 ms timeout and is reset each main-loop pass. If the loop stalls, it resets the MCU. It does not independently interrupt battery current; safe behavior through reset depends on the board's gate circuitry and must be verified. |
| **OVP (charging overvoltage)** | Charge PWM is set to zero when measured voltage exceeds the effective charge target by 50 mV. A latched OVP fault is raised after 3 consecutive samples above the greater of the effective target or chemistry full-charge target by 150 mV, while charging current is at least 10 mA. An independent hard-limit OVP also latches when voltage exceeds chemistry full-charge target by 100 mV at low current (10–50 mA), guarding against IR-compensation overshoot near taper. |
| **OCP (overcurrent)** | During charging, current above 130% of the current reference plus 100 mA for 100 ms latches OCP. A separate active-cycle guard also latches OCP after 3 consecutive samples above +1450 mA or below -1450 mA. |
| **UVP / discharge undervoltage** | Discharge stops when voltage is at/below the selected cutoff (never below the chemistry minimum cutoff) for 3 consecutive control samples, then confirms after a 300 ms unloaded rest. A hard floor 150 mV below the chemistry minimum triggers an immediate rest check and finish. This is a discharge cutoff, not a separately latched `FAULT_UVP`; the UVP fault code currently exists in the enum/UI only and is not set by the firmware. |

The firmware also stops or faults an active channel on open/disconnected
battery conditions, 3 consecutive INA233 telemetry failures, trickle timeout,
or cycle timeout. Charge, storage, and discharge cycles time out after 6 hours;
capacity cycles time out after 10 hours. Latched faults are shown on the
dashboard and prevent another operation until MCU reset. Find and correct the
cause before restarting.

Do not treat these software checks as a substitute for correctly rated fuses,
independent cell protection, thermal protection, and hardware overvoltage and
overcurrent cutoffs. Validate the assembled hardware and protection behavior
before connecting a cell.

## Source layout

```text
include/   Configuration and interfaces for battery, control, sensors, UI, and I/O
src/       AVR firmware implementation and main cooperative scheduler
toolchain/ Windows AVR-GCC toolchain
build/     Generated firmware.elf and firmware.hex
```

## Build and flash

Install GNU Make and make the AVR-GCC tools available on `PATH`, or pass their
paths as Make variables. The default target builds `build/firmware.hex` for an
ATmega328P clocked at 14.7456 MHz:

```sh
make
```

To remove generated build outputs:

```sh
make clean
```

Example USBasp command:

```sh
avrdude -c usbasp -p m328p -U flash:w:build/firmware.hex:i
```

Do not flash the board or change fuse settings until the MCU clock source,
fuses, programmer, board wiring, and target hardware have been independently
verified.
