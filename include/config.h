#ifndef CONFIG_H
#define CONFIG_H

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdbool.h>
#include <stdint.h>

/* ATmega328P-PU external crystal frequency: 14.7456 MHz */
#ifndef F_CPU
#define F_CPU 14745600UL
#endif

/* -------------------------------------------------------------------------
 * I2C / TWI Configuration (388 kHz: TWBR = 11, TWSR = 0)
 * ------------------------------------------------------------------------- */
#define TWI_TWBR_VALUE         11u
#define TWI_CLOCK_HZ           388000UL
#define OLED_I2C_ADDRESS       0x3Cu

/* INA233 7-bit I2C addresses */
#define INA233_CH1_I2C_ADDRESS 0x40u
#define INA233_CH2_I2C_ADDRESS 0x45u
#define INA233_CH3_I2C_ADDRESS 0x41u
#define INA233_CH4_I2C_ADDRESS 0x44u

/* INA233 Register Map (PMBus) */
#define INA233_REG_CONFIG           0x00u
#define INA233_REG_SHUNT_VOLTAGE    0x01u
#define INA233_REG_BUS_VOLTAGE      0x88u
#define INA233_REG_POWER            0x03u
#define INA233_REG_CURRENT          0x89u
#define INA233_REG_CALIBRATION      0xD4u
#define INA233_REG_ADC_CONFIG       0xD0u /* P09-SAFETY */
/* MFR_ADC_CONFIG (0xD0): default 0x4127 = [15:12]=0100, AVG=000(1), VBUSCT=001(204us), VSHCT=001(204us), MODE=111(cont).
 * Set 0x4327 = [15:12]=0100, AVG=001(4), VBUSCT=100(1.1ms), VSHCT=100(1.1ms), MODE=111(cont shunt+bus).
 * Update period = 4 * (1.1 ms + 1.1 ms) = 8.8 ms (<= 10 ms; rejects 28.8/57.6 kHz switching ripple). */
#define INA233_ADC_AVG_CONFIG       0x4327u
#define INA233_REG_MASK_ENABLE      0x06u
#define INA233_REG_ALERT_LIMIT      0x07u
#define INA233_REG_MANUFACTURER_ID  0xFEu
#define INA233_REG_DIE_ID           0xFFu
#define INA233_REG_READ_EIN         0x86u
#define INA233_REG_READ_VBUS        0x88u
#define INA233_REG_READ_IIN         0x89u
#define INA233_REG_CLEAR_EIN        0xD6u

/* Nominal shunt = 33.3 mOhm; 0.00512/(50 uA * Rshunt) = 3075 -> 0x0C03.
 * This gives 50 uA/bit current, 1.25 mW/bit power, and 1.25 mV/bit bus voltage. */
#define INA233_CALIBRATION_VAL      0x0C03u
#define INA233_VBUS_MV_NUM          5UL
#define INA233_VBUS_MV_DEN          4UL
#define INA233_CURRENT_LSB_PER_MA   20L
#define INA233_POWER_MW_NUM         5UL
#define INA233_POWER_MW_DEN         4UL

/* Power-stage control is enabled only after safe-boot output latching. */
#define POWER_STAGE_CONTROL_ENABLED 1u

/* Shared INA233 Alert line: PD5 (active-low, 5.1 kOhm pull-up) */
#define INA233_ALERT_DDR       DDRD
#define INA233_ALERT_PORT      PORTD
#define INA233_ALERT_PIN       PIND
#define INA233_ALERT_BIT       PD5

/* -------------------------------------------------------------------------
 * Rotary Encoder HW-040 Configuration
 * CLK = PC1, DT = PC2, Switch = PC3 (active-low, 100 nF hardware debounce C17)
 * ------------------------------------------------------------------------- */
#define ENCODER_DDR            DDRC
#define ENCODER_PORT           PORTC
#define ENCODER_PIN            PINC
#define ENCODER_CLK_BIT        PC1
#define ENCODER_DT_BIT         PC2
#define ENCODER_SWITCH_BIT     PC3

/* P01/P02/P07 - Unified encoder scaling and direction */
#define ENC_TICKS_PER_ACTION 2
#define ENC_DIR_SIGN (-1)

/* P03/P04/P05 - PD4 software tone generation via Timer2 overflow */
#define BUZZER_DDR             DDRD
#define BUZZER_PORT            PORTD
#define BUZZER_PIN             PIND
#define BUZZER_BIT             PD4
/* P06 - IR compensation and default capacity */
#define R_INT_MOHM_LIION       120
#define R_INT_MOHM_LIFEPO4     90
#define CAP_DEFAULT_MAH_LIION    2500U /* P06-FIX */
#define CAP_DEFAULT_MAH_LIFEPO4  1500U /* P06-FIX */

/* -------------------------------------------------------------------------
 * Power Stages Pin Mapping
 * CH1 Charge PWM:     PB1 (OC1A) - Active-LOW P-MOSFET (AO3415)
 * CH1 Discharge Gate: PB0        - Active-HIGH N-MOSFET (SI2300DS)
 * CH2 Charge PWM:     PB2 (OC1B) - Active-LOW P-MOSFET (AO3415)
 * CH2 Discharge Gate: PB5        - Active-HIGH N-MOSFET (SI2300DS)
 *
 * Expansion pins:
 * CH3 Charge PWM:     PB3 (OC2A) - Active-LOW P-MOSFET
 * CH3 Discharge Gate: PB4        - Active-HIGH N-MOSFET
 * CH4 Charge PWM:     PD3 (OC2B) - Active-LOW P-MOSFET
 * CH4 Discharge Gate: PC0        - Active-HIGH N-MOSFET
 * ------------------------------------------------------------------------- */
#define CHARGE1_BIT            PB1
#define CHARGE2_BIT            PB2
#define CHARGE3_BIT            PB3
#define CHARGE4_BIT            PD3

#define DISCHARGE1_BIT         PB0
#define DISCHARGE2_BIT         PB5
#define DISCHARGE3_BIT         PB4
#define DISCHARGE4_BIT         PC0

/* Number of active channels (CH1 Li-Ion + CH2 LiFePO4 enabled by default) */
#define ACTIVE_CHANNELS        2u

/* Total schematic channels */
#define TOTAL_CHANNELS         4u

/* PWM safety clamp: max duty ~97.7% (8-bit equiv 250/256; 9-bit ICR1=511 -> 500/512).
 * Vcell_max(CC) = Vin * D_max - I * R_loop. At 94% / 5 V / 1.2 A / 490 mOhm this was only ~4.10 V,
 * which is why CC collapsed near 4.06 V. VERIFY with an open-loop sweep + scope (min off-time
 * 12/512 * 34.7 us = 0.8 us) before trusting this value. */
#define PWM_MAX_DUTY           250u
#define CHG_PWM_9BIT_TOP       511u  /* Timer1 Mode 14 ICR1=511 -> 28.800 kHz exact */
#define CHG_OCR9_MAX           500u  /* ~97.7% top-end duty; confirm by open-loop sweep */
#define CHG_DUTY_Q12_MAX       ((uint16_t)CHG_OCR9_MAX * 8u) /* 4000 = 250 * 16 (Q8.4 equiv) */

/* -------------------------------------------------------------------------
 * Charging Control Plant Assumptions & PI Gain Derivation (T = 20 ms)
 * Duty u is Q8.4 equivalent (1/4096 full-scale = 1/16 of 8-bit OCR, 1.221 mV/LSB @ 5V).
 * ASSUMPTION: Vin_nom = 5000 mV, R_loop_nom = 490 mOhm -> K_nom = 40 mA/8bOCR = 2.50 mA/Q8.4.
 * ASSUMPTION: R_loop_min = 250 mOhm (2xK_nom) -> K_max = 80 mA/8bOCR = 5.00 mA/Q8.4.
 * ASSUMPTION: 0.5xK_nom -> K_low = 20 mA/8bOCR = 1.25 mA/Q8.4.
 * CC PI (gains in 1/256 of Q8.4 per mA, i.e. Q8.12 accumulator):
 *   Ki_tick = 20/256 = 0.078125 Q8.4/(mA*tick) (Ki = 3.906 Q8.4/(mA*s))
 *   Kp      =  8/256 = 0.03125  Q8.4/mA
 *   Check G = Ki*K*T, Kp*K:
 *     0.5xK (1.25): G = 0.098, Kp*K = 0.039 -> dom pole z=0.907, 4tau=815 ms (< 1 s)
 *     1.0xK (2.50): G = 0.195, Kp*K = 0.078 -> dom pole z=0.822, 4tau=408 ms (< 500 ms)
 *     2.0xK (5.00): G = 0.391 (<= 0.4), Kp*K = 0.156 (<= 0.2) -> real poles, stable
 * CV PI (K_v = K * R_int_est <= Vin/4096 = 1.221 mV/Q8.4; nom K_v = 2.50*0.12 = 0.30 mV/Q8.4):
 *   Ki_v_tick = 48/256 = 0.1875 Q8.4/(mV*tick), Kp_v = 16/256 = 0.0625 Q8.4/mV
 *   At K_v = 1.221: G_v = 0.229 (<= 0.4), Kp_v*K_v = 0.076 (<= 0.2). At 0.30: G_v = 0.056.
 * ------------------------------------------------------------------------- */
#define CHG_VIN_EST_MV         5000u /* ASSUMPTION: nominal 5 V USB supply */
#define CHG_VIN_SEED_MV        5400u /* ASSUMPTION: upper-bound Vin for zero-inrush feed-forward */
#define CHG_R_LOOP_MIN_MOHM    250u  /* ASSUMPTION: worst-case minimum buck+cell loop resistance */
#define CHG_R_LOOP_NOM_MOHM    490u  /* ASSUMPTION: nominal buck+cell loop resistance */
#define CHG_CC_KP_Q8           8L
#define CHG_CC_KI_TICK_Q8      20L
#define CHG_CV_KP_Q8           16L
#define CHG_CV_KI_TICK_Q8      48L
#define CHG_I_SLEW_MA_PER_TICK 10u   /* <= 500 mA/s on 20 ms tick */
#define CHG_SOFTSTART_STEP_Q4  256u  /* 16 8-bit counts/tick up to feed-forward below OCV */
#define CHG_MODE_DWELL_MS      300u
#define CHG_LIMITED_HOLD_MS    2000u
#define CHG_TERM_MIN_RUN_MS    5000u
#define CHG_OCP_HOLD_MS        100u
#define CHG_OCP_LIMIT_PCT      130u
#define CHG_OCP_OFFSET_MA      100u
#define CHG_HARD_OCP_MAX_MA    2200u
#define CHG_OVP_CUT_MV         50u
#define CHG_TERM_VOLTAGE_MARGIN_MV 50u
/* Periodic UI voltage snapshots reduce load-dependent IR error, but are not
 * fully relaxed electrochemical OCV measurements. */
#define UI_OCV_PROBE_INTERVAL_MS  5000u
#define UI_OCV_PROBE_SETTLE_MS    150u
#define UI_OCV_PROBE_HOLD_MS      200u
#define CHG_OCV_PROBE_INTERVAL_MS 3000u
#define CHG_OCV_PROBE_EARLY_MS    300u
#define CHG_OCV_PROBE_TICKS       2u    /* 40 ms PWM=0 for > 2x INA233 8.8 ms conversions */
#define CHG_OCV_PROBE_MIN_I_MA    150
#define CHG_R_PATH_MAX_MOHM       1000u
#define CHG_IR_COMP_MAX_MV        350u
#define CHG_SAMPLE_MAX_AGE_MS  10u
#define CHG_DT_MIN_US          15000UL
#define CHG_DT_MAX_US          25000UL

/* Non-blocking FET dead-time (>= 5.0 ms physical on 1 ms tick) */
#define CHANNEL_DEADTIME_MS    6u

typedef enum {
    CH_MODE_OFF = 0,
    CH_MODE_CHARGE,
    CH_MODE_DISCHARGE
} channel_mode_t;

typedef enum {
    MODE_OWNER_NONE = 0,
    MODE_OWNER_CHARGE,
    MODE_OWNER_DISCHARGE,
    MODE_OWNER_STORAGE,
    MODE_OWNER_CAPACITY
} mode_owner_t;

typedef enum {
    STATE_IDLE = 0,
    STATE_DISCONNECTED,
    STATE_RUNNING,
    STATE_DONE,
    STATE_FAULT
} channel_top_state_t;

enum {
    FAULT_NONE = 0u,
    FAULT_OVP,
    FAULT_OCP,
    FAULT_UVP,
    FAULT_OPEN,
    FAULT_I2C,
    FAULT_TIMEOUT
};

/* Per-channel battery chemistry configuration. */
typedef struct {
    uint16_t v_full_mv;
    uint16_t v_storage_mv;
    uint16_t v_min_cutoff_mv;
    uint16_t v_dsg_menu_max_mv;
    uint16_t v_trickle_enter_mv;
    uint16_t v_trickle_exit_mv;
    uint16_t i_trickle_ma;
    uint8_t  soc_lut_count;
    const uint16_t *soc_voltage_mv;
    const uint8_t  *soc_percent;
} batt_chemistry_t;

typedef struct {
    volatile uint8_t *chg_port;
    uint8_t chg_mask;
    volatile uint8_t *tccr_a;
    uint8_t com_mask;
    volatile uint8_t *ocr_reg;
    volatile uint8_t *dsg_port;
    uint8_t dsg_mask;
    uint8_t ina233_addr;
    PGM_P   name_p;
    batt_chemistry_t chem;
} ChannelDesc_t;

typedef struct {
    channel_top_state_t top_state;
    mode_owner_t owner;
    uint32_t cycle_start_ms;
    uint32_t cycle_elapsed_ms;
    uint32_t last_dsg_step_ms;
    uint16_t v_bat_mv;
    int16_t  i_bat_ma;
    uint16_t selected_current_ma;
    uint8_t  selected_cutoff_idx;
    uint8_t  i2c_fail_count;
    uint8_t  fault_code;
    bool     sample_valid;
} ChannelState_t;

extern ChannelState_t g_channels[ACTIVE_CHANNELS];

void Channel_GetDesc(uint8_t channel, ChannelDesc_t *out);
void Channel_GetChemistry(uint8_t channel, batt_chemistry_t *out);
bool Channel_SetMode(uint8_t channel, channel_mode_t mode);
void Channel_StartMode(uint8_t channel, mode_owner_t owner, uint16_t current_ma, uint16_t cutoff_mv);
void Channel_StopMode(uint8_t channel);
void Channel_ResetCycleTimer(uint8_t channel);
uint32_t Channel_GetCycleElapsedMs(uint8_t channel);

/* -------------------------------------------------------------------------
 * Timer0 System Timebase Configuration (19.2 kHz Exact)
 * Prescaler = 8, OCR0A = 95 -> 14,745,600 / (8 * 96) = 19,200 Hz EXACT
 * 1.000 ms accumulator: acc += 1000; if (acc >= 19200) { acc -= 19200; ms++; }
 * ------------------------------------------------------------------------- */
#define TIMER0_PRESCALER       8UL
#define TIMER0_OCR0A           95u
#define TIMER0_FREQ_HZ         19200u
#define TIMER0_TICK_INC        1000u

/* -------------------------------------------------------------------------
 * Battery Chemistry & Threshold Limits (in millivolts and milliamperes)
 * ------------------------------------------------------------------------- */
#define BATT_PRESENCE_THRESHOLD_MV 650u /* < 0.65 V treated as disconnected */

/* CH1 (Li-Ion): Full 4.20V | Storage 3.80V | Cutoff 3.00V | Trickle <2.80V -> 3.00V */
#define CH1_FULL_CHARGE_MV     4200u
#define CH1_STORAGE_MV         3800u
#define CH1_SAFE_CUTOFF_MV     3000u
#define CH1_DSG_MENU_MAX_MV    4100u
#define CH1_TRICKLE_ENTER_MV   2800u
#define CH1_TRICKLE_EXIT_MV    3000u
#define CH1_TRICKLE_CURRENT_MA 100u

#define CH1_SOC_LUT_COUNT 7u
#define CH1_SOC_VOLTAGE_LUT { 3000u, 3500u, 3700u, 3800u, 3950u, 4100u, 4200u }
#define CH1_SOC_PERCENT_LUT { 0u, 10u, 25u, 50u, 75u, 90u, 100u }
extern const uint16_t CH1_SOC_VOLTAGE_MV[CH1_SOC_LUT_COUNT] PROGMEM;
extern const uint8_t  CH1_SOC_PERCENT[CH1_SOC_LUT_COUNT] PROGMEM;

/* CH2 (LiFePO4): Full 3.65V | Storage 3.30V | Cutoff 2.50V | Trickle <2.30V -> 2.50V */
#define CH2_FULL_CHARGE_MV     3650u
#define CH2_STORAGE_MV         3300u
#define CH2_SAFE_CUTOFF_MV     2500u
#define CH2_DSG_MENU_MAX_MV    3500u
#define CH2_TRICKLE_ENTER_MV   2300u
#define CH2_TRICKLE_EXIT_MV    2500u
#define CH2_TRICKLE_CURRENT_MA 100u

#define CH2_SOC_LUT_COUNT 7u
#define CH2_SOC_VOLTAGE_LUT { 2500u, 3000u, 3200u, 3280u, 3330u, 3450u, 3650u }
#define CH2_SOC_PERCENT_LUT { 0u, 10u, 20u, 50u, 80u, 95u, 100u }
extern const uint16_t CH2_SOC_VOLTAGE_MV[CH2_SOC_LUT_COUNT] PROGMEM;
extern const uint8_t  CH2_SOC_PERCENT[CH2_SOC_LUT_COUNT] PROGMEM;

/* CH3 / CH4 Configurable Chemistry Defaults (overridable via build flags) */
#ifndef CH3_FULL_CHARGE_MV
#define CH3_FULL_CHARGE_MV     CH1_FULL_CHARGE_MV
#define CH3_STORAGE_MV         CH1_STORAGE_MV
#define CH3_SAFE_CUTOFF_MV     CH1_SAFE_CUTOFF_MV
#define CH3_DSG_MENU_MAX_MV    CH1_DSG_MENU_MAX_MV
#define CH3_TRICKLE_ENTER_MV   CH1_TRICKLE_ENTER_MV
#define CH3_TRICKLE_EXIT_MV    CH1_TRICKLE_EXIT_MV
#define CH3_TRICKLE_CURRENT_MA CH1_TRICKLE_CURRENT_MA
#define CH3_SOC_LUT_COUNT      CH1_SOC_LUT_COUNT
#define CH3_SOC_VOLTAGE_MV     CH1_SOC_VOLTAGE_MV
#define CH3_SOC_PERCENT        CH1_SOC_PERCENT
#endif

#ifndef CH4_FULL_CHARGE_MV
#define CH4_FULL_CHARGE_MV     CH2_FULL_CHARGE_MV
#define CH4_STORAGE_MV         CH2_STORAGE_MV
#define CH4_SAFE_CUTOFF_MV     CH2_SAFE_CUTOFF_MV
#define CH4_DSG_MENU_MAX_MV    CH2_DSG_MENU_MAX_MV
#define CH4_TRICKLE_ENTER_MV   CH2_TRICKLE_ENTER_MV
#define CH4_TRICKLE_EXIT_MV    CH2_TRICKLE_EXIT_MV
#define CH4_TRICKLE_CURRENT_MA CH2_TRICKLE_CURRENT_MA
#define CH4_SOC_LUT_COUNT      CH2_SOC_LUT_COUNT
#define CH4_SOC_VOLTAGE_MV     CH2_SOC_VOLTAGE_MV
#define CH4_SOC_PERCENT        CH2_SOC_PERCENT
#endif

#define DSG_CUTOFF_STEP_MV         100u
#define DSG_ABS_MIN_DROP_MV        200u
#define DSG_REST_MS                1000UL
#define DSG_CUTOFF_CONFIRM_SAMPLES 24u
#define DSG_HARD_FLOOR_DROP_MV     250u


/* Storage deadband: +/-0.02 V, settle 200 ms */
#define STORAGE_DEADBAND_MV    20u
#define STORAGE_SETTLE_MS      200u
#define STORAGE_MAX_PASSES     3u
#define STORAGE_VERIFY_REST_MS 2000UL

/* Scheduler & Capacity timings */
#define CAPACITY_OCV_PAUSE_MS  1000u
#define CAPACITY_EIN_POLL_MS   1000u
#define CAP_CUTOFF_LIION_MV    2800u
#define TELEMETRY_PERIOD_MS    50u
#define CONTROL_PERIOD_MS      20u
#define DISCHARGE_PERIOD_MS    50u
#define GUI_PERIOD_MS          250u
#define I2C_FAULT_LIMIT        3u

/* GUI current range */
#define CHG_CURRENT_MIN_MA     100u
#define CHG_CURRENT_MAX_MA     1500u
#define CHG_CURRENT_STEP_MA    100u
#define CHG_CURRENT_DEFAULT_MA 700u
#define CHG_CUTOFF_CURRENT_MA  50u
#define CHG_CV_TERMINATION_MS  3000u

/* -------------------------------------------------------------------------
 * Charging State Machine
 * ------------------------------------------------------------------------- */
typedef enum {
    CHG_STATE_IDLE = 0,
    CHG_STATE_TRICKLE,
    CHG_STATE_CC,
    CHG_STATE_CV,
    CHG_STATE_LIMITED,
    CHG_STATE_DONE,
    CHG_STATE_FAULT
} charging_state_t;

/* -------------------------------------------------------------------------
 * Discharging State Machine
 * ------------------------------------------------------------------------- */
typedef enum {
    DSG_STATE_IDLE = 0,
    DSG_STATE_ACTIVE,
    DSG_STATE_REST_CHECK,
    DSG_STATE_DONE,
    DSG_STATE_FAULT
} discharging_state_t;

/* -------------------------------------------------------------------------
 * Storage State Machine
 * ------------------------------------------------------------------------- */
typedef enum {
    STG_STATE_IDLE = 0,
    STG_STATE_ASSESS,
    STG_STATE_SUB_CHARGE,
    STG_STATE_SUB_DISCHARGE,
    STG_STATE_DONE
} storage_state_t;

/* -------------------------------------------------------------------------
 * Capacity Test State Machine
 * ------------------------------------------------------------------------- */
typedef enum {
    CAP_STATE_IDLE = 0,
    CAP_STATE_STAGE1_DISCHARGE,
    CAP_STATE_STAGE2_CHARGE,
    CAP_STATE_DONE
} capacity_state_t;

/* -------------------------------------------------------------------------
 * System timebase (provided by main.c / timer0 ISR)
 * ------------------------------------------------------------------------- */
extern volatile uint32_t g_sys_millis;

uint32_t sys_millis(void);

#endif /* CONFIG_H */

/* P01 P02 P04 P06 P07 */
