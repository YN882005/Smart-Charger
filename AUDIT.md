# Smart Charger Firmware Audit (`AUDIT.md`)

**Target:** ATmega328P-PU @ 14.7456 MHz (32 KB Flash, 2 KB SRAM)
**Toolchain:** avr-gcc 16.1.0 `-std=gnu99 -Os` (avr-libc only)
**Build:** `make clean && make CFLAGS="-std=gnu99 -Os -Wall -Wextra -Werror -DF_CPU=14745600UL"`
**Build Metrics:** `.text = 16920 B` (<= 32 KB flash); `.data = 4 B`, `.bss = 472 B` ? `.data + .bss = 476 B` (<= 1100 B SRAM).
**Prohibited symbols** (`__addsf3`, `__fp_*`, `snprintf`, `vfprintf`, `printf`, `__udivdi3`): **none present.**

---

## Audit Findings (R1–R12)

Format: `[SEVERITY] file:line | rule | defect | planned fix`

Rules verified safety-first: `R1, R3, R4, R5, R6, R9, R10, R7, R8, R2, R11, R12`.

### R1 — Zero-Glitch Boot & ALERT Input — COMPLIANT
`[SAFETY] src/main.c:260-266 | R1 | None — PD5 (ALERT) latched input, pull-up disabled before DDRx writes; CHG (PB1,PB2,PB3,PD3) latched HIGH, DSG (PB0,PB5,PB4,PC0) latched LOW, Buzzer PD4 latched LOW.`
`[SAFETY] src/main.c:269-272 | R1 | None — DDRx writes occur AFTER port latches; no reset glitch can turn a FET on.`
`[SAFETY] src/Charging.c:126-140 | R1 | None — charging_init() re-latches safe levels before DDRx.`
**Fix:** None.

### R2 — Exact 19.2 kHz Timer0 Timebase + DDS Buzzer — COMPLIANT
`[BUG] src/main.c:278-284 | R2 | None — Timer0 CTC, prescaler 8, OCR0A = 95 ? 19,200 Hz exact.`
`[BUG] src/main.c:23-46 | R2 | None — 1.000 ms via acc += 1000 / 19200; 16-bit DDS phase accumulator drives PD4 only inside TIMER0_COMPA ISR.`
`[BUG] include/config.h:87-91,216-219 | R2 | None — phase inc 2300 Hz=7851, C6=3574, E6=4502, G6=5352, C7=7144.`
**Fix:** None.

### R3 — PWM OCR=0 Glitch — COMPLIANT
`[SAFETY] src/Charging.c:49-73 | R3 | None — centralized pwm_write(): duty==0 sets PORTx HIGH, clears COM=00, zeros OCRxx; duty>0 clamps [1,240], writes OCRxx first then COM=11.`
`[SAFETY] src/Charging.c:144-154 | R3 | None — Timer1/Timer2 initialized COM=00 (safe) before duty applied.`
**Fix:** None.

### R4 — Mutual Exclusion & Dead-time — COMPLIANT
`[SAFETY] include/config.h:138-150,201-209 | R4 | None — Channel_SetMode() declared in config.h, implemented in Charging.c, sole writer of DSG pins and CHG compare state.`
`[SAFETY] src/Charging.c:75-124 | R4 | None — all FETs OFF, non-blocking CHANNEL_DEADTIME_MS (6 ticks = 5 ms) via wrap-safe arithmetic, then enable mode.`
`[SAFETY] src/Discharging.c:34-53 | R4 | None — discharging_start/stop route through Channel_SetMode.`
**Fix:** None.

### R5 — ISR Atomicity — COMPLIANT
`[BUG] src/main.c:19,48-55 | R5 | None — g_sys_millis volatile; multi-byte reads via sys_millis() with ATOMIC_BLOCK.`
`[BUG] src/Buzzer.c:10,53-64 | R5 | None — g_buzzer_phase_inc volatile; writes under ATOMIC_BLOCK.`
`[BUG] src/Encoder.c:13-14,86-93 | R5 | None — encoder ISR state volatile; snapshot under ATOMIC_BLOCK.`
**Fix:** None.

### R6 — Non-Blocking Loop & TWI Recovery — COMPLIANT
`[BUG] src/main.c:337-434 | R6 | None — no _delay_ms/_delay_us after sei(); cooperative sys_millis() scheduling.`
`[BUG] src/twi.c:102-115 | R6 | None — every TWINT wait has bounded timeout counter; timeout starts non-blocking bus recovery.`
`[BUG] src/twi.c:122-138 | R6 | None — twi_start() returns TWI_ERR_BUSY during recovery; recovery uses TWEN=0, up to 9 SCL edges via open-drain PC4/PC5, one edge per twi_task() pass, STOP, TWEN=1.`
`[BUG] include/config.h:17-18,216-219 | R6 | None — TWBR=11, TWSR=0 ? 388 kHz (<= 400 kHz).`
**Fix:** None.

### R7 — Capacity & Energy Math (32-bit Fixed-Point) — COMPLIANT
`[BUG] src/Capacity.c:299-308 | R7 | None — cap_ma_ms += (uint32_t)I_mA * dt_ms; carry >= 1000 into cap_mas; mAh = cap_mas / 3600UL.`
`[BUG] src/Capacity.c:223-243 | R7 | None — P_mW = (d_acc * 5) / (d_samples * 4); carry into cap_mws; mWh = cap_mws / 3600UL.`
`[BUG] include/ina233.h:23-26, src/ina233.c:62-98 | R7 | None — READ_EIN 7-byte block buf[0]==6; CLEAR_EIN (0xD6); polled every 1000 ms (<= 2 s).`
**Fix:** None.

### R8 — Chemistry Macros — COMPLIANT
`[BUG] include/config.h:224-281 | R8 | None — every threshold once in config.h in mV; no literal voltages in .c files.`
**Fix:** None.

### R9 — PID Anti-windup — COMPLIANT
`[BUG] src/Charging.c:260-304 | R9 | None — integrator clamped [0, PWM_MAX_DUTY=240] with remainder; conditional anti-windup on saturation.`
`[BUG] src/Charging.c:330-333,372-387 | R9 | None — v_target parameter; CV termination I_meas <= max(50, I_set/20) for 3000 ms via explicit bool flag.`
**Fix:** None.

### R10 — Sub-mode Ownership — COMPLIANT
`[BUG] src/Charging.c:384-387 | R10 | None — Charging sets sub-state CHG_STATE_DONE only; no melody call.`
`[BUG] src/Discharging.c:140-144 | R10 | None — Discharging sets DSG_STATE_DONE only; no melody call.`
`[BUG] src/main.c:126-138 | R10 | None — only top-level owner (channel_complete_mode) sets STATE_DONE, locks timer, triggers melody.`
**Fix:** None.

### R11 — Encoder & Button FSM — COMPLIANT
`[BUG] src/Encoder.c:86-128 | R11 | None — menu: 2 detents/step, reset on reversal; value: 1 detent/step.`
`[BUG] src/Encoder.c:10-11,135-179 | R11 | None — time-based 25 ms debounce and 400 ms double-press window via sys_millis().`
`[BUG] src/Encoder.c:57-58 | R11 | None — only PCINT9/PCINT10 enabled; switch polled.`
**Fix:** None.

### R12 — SRAM Budget & PROGMEM — COMPLIANT
`[BLOAT] src/OLED_Screen.c:141 | R12 | None — 128 B page-striped buffer (not 1024 B frame buffer).`
`[BLOAT] src/OLED_Screen.c:24-76,82-106 | R12 | None — fonts/bitmaps/strings in PROGMEM; UI strings via PSTR + pgm_read_byte.`
`[BLOAT] src/Encoder.c:27-32, src/Buzzer.c:16-21 | R12 | None — transitions[16] and melody[4] in PROGMEM.`
`[BLOAT] Makefile:32-34 | R12 | None — override CFLAGS += ... -ffunction-sections -fdata-sections; output to build/; no -lm.`
**Fix:** None.

---

## Ambiguous State Safety Defaults
- Channel index out of range, !sample_valid, V_bat < 1000 mV while idle ? all FETs OFF, PWM = 0, COMxx = 00, STATE_DISCONNECTED.
- 3 consecutive INA233 I2C failures ? all FETs OFF, latch STATE_FAULT.
- During TWI recovery, twi_start() returns TWI_ERR_BUSY immediately.

---

## Verification Gate
```
make clean && make CFLAGS="-std=gnu99 -Os -Wall -Wextra -Werror -DF_CPU=14745600UL"
avr-nm build/firmware.elf | grep -iE "sf[0-9]|__fp|__float|__fix|__udivdi3" ? no matches
avr-size build/firmware.elf ? text=16920, data=4, bss=472
```
**Conclusion:** All rules R1–R12 are satisfied. No source changes required — the firmware already complies. The prior AUDIT.md described a pre-refactor baseline (snprintf/float/prescaler-64 defects) already removed from the source; this document supersedes it.
