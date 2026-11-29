/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "st7789.h"
#include "mppt_ui.h"
#include "mppt_measure.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifndef BUCK_TEST_ENABLE
#define BUCK_TEST_ENABLE 1 /* BENCH CV/estimated CC: 12 V, NO battery. */
#endif
/* Menu integration: override even a command-line BUCK_TEST_ENABLE=1.
 * Buttons short their input to GND; GPIO pull-ups keep released inputs HIGH.
 * PB1=BT1, PB15=BT2, PB14=BT3, PB13=BT4, PB12=BT5. */
#ifndef BUTTON_UI_ENABLE
#define BUTTON_UI_ENABLE 1
#endif
/* This deliverable is UI/load simulation only, even if UI mode is overridden.
 * Simulated charge/load requests must NEVER energize real outputs. */
#undef BUCK_TEST_ENABLE
#define BUCK_TEST_ENABLE 0
#define BUTTON_DEBOUNCE_MS 30U
#define BUTTON_HOLD_MS 800U
#define BUTTON_REPEAT_MS 150U
/* BENCH ONLY: 12 V input, NO battery or other source at Vout.
 * VCC driver is NOT measured; ADS checks are NOT short-circuit protection.
 * Keep the user's calibrated mppt_measure files unchanged.
 */
#define BUCK_POWER_WAIT_MS       2000U
#define BUCK_VIN_STABLE_MS        500U
#define BUCK_RELAY_WAIT_MS        200U
#define BUCK_RELAY_STABLE_MS      500U
#define BUCK_RELAY_TIMEOUT_MS    2000U
#define BUCK_ADS_TIMEOUT_MS      5000U
#define BUCK_DATA_MAX_AGE_MS      150U
#define CV_PERIOD_MS              50U
#define CV_REF_STEP_V          0.010f
#define CV_LOW_V               1.500f
#define CV_HIGH_V ((float)app_settings.vout_mV / 1000.0f)
#define CV_DEADBAND_V          0.030f
#define CV_STABLE_BAND_V       0.060f
#define CV_STABLE_MS            1000U
#define CV_LOW_HOLD_MS         15000U
#define CV_REACH_TIMEOUT_MS    20000U
#define CV_LIMIT_TIMEOUT_MS     2000U
#define CV_TRACK_MARGIN_V      0.350f
#define CV_TRACK_TRIP_MS         200U
#define BUCK_VIN_START_MIN_V ((float)app_settings.vin_min_mV / 1000.0f)
#define BUCK_VIN_START_MAX_V ((float)app_settings.vin_max_mV / 1000.0f)
#define BUCK_VIN_RUN_MIN_V       11.0f
#define BUCK_VIN_RUN_MAX_V       13.0f
#define BUCK_VIN_DRIFT_MAX_V      0.3f
#define BUCK_VOUT_BEFORE_ON_V     0.2f
#define BUCK_VOUT_MAX_V           2.0f
#define BUCK_VOUT_RUN_MAX_V       3.0f /* Only while PWM ramps/runs at up to 20%. */
#define BUCK_CURRENT_LIMIT_A     0.3f
/* Fixed zero offsets measured with NO fan/load, SD LOW, on this board at 12 V.
 * Do not learn/adapt these values while the charger is operating.
 * mppt_measure.c still reports current relative to MPPT_CURRENT_ZERO_V;
 * this main applies the matching correction to control AND display.
 */
#define BUCK_ACS_ZERO_OFF_V       2.499f
#define BUCK_ACS_ZERO_ON_V        2.419f
#define BUCK_PWM_HZ             50000U
#define BUCK_INITIAL_CCR           72U /* 5% of 1440 */
#define BUCK_MAX_CCR              288U /* Hard cap 20%; never increased on error. */
#define CV_CCR_STEP                 2U /* <=0.139 percentage point per fresh update. */
/* BENCH settings, NOT a 12 V battery charging profile. Input ACS only.
 * Iout_est = Vin * Iin / Vout assumes unity efficiency in steady state.
 * Sensor offset/noise and stored energy invalidate any safety-bound claim.
 * This slow supervisory loop is NOT fast short-circuit protection. */
#define CC_EST_LIMIT_MA app_settings.current_limit_mA
#define CC_EST_LIMIT_A ((float)CC_EST_LIMIT_MA / 1000.0f)
#define CC_EST_HYST_A            0.020f
#define CC_EST_MIN_VOUT_V        0.250f
#define CC_EST_START_TIMEOUT_MS   500U
#define CC_EST_FLOOR_TIMEOUT_MS   500U
#if MPPT_ADS_CURRENT_CH != 2U || MPPT_ADS_VIN_CH != 1U || MPPT_ADS_VOUT_CH != 0U
#error "Check mppt_measure.h: A0=Vout, A1=Vin, A2=ACS712 required."
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
typedef enum {
    BUCK_WAIT_POWER = 0, BUCK_RELAY_SETTLE,
    BUCK_RAMP, BUCK_RUNNING, BUCK_FAULT
} BuckState;
static BuckState buck_state = BUCK_WAIT_POWER;
static const char *buck_message = "WAIT POWER | OFF";
static uint32_t boot_ms, state_ms, stable_ms, last_ads_errors;
static uint16_t buck_ccr;
static uint8_t vin_stable, ads_seen;
static float vin_reference;
static uint32_t relay_sample_ms, relay_good_ms;
static uint8_t relay_good;
static float relay_vin_reference;
static uint8_t relay_commanded_on;
/* Debug Watch: cv_reference_V, cv_target_V, cv_phase, buck_ccr.
 * Deliberately slow incremental voltage feedback, not a tuned charger PI loop.
 */
static float cv_reference_V, cv_target_V;
static uint8_t cv_phase, cv_good, cv_limited, cv_tracking_high;
static uint32_t cv_sample_ms, cv_control_ms, cv_phase_ms, cv_good_ms;
static uint32_t cv_hold_ms, cv_limit_ms, cv_track_ms;
static uint8_t cc_active, cc_floor, cc_low_voltage;
static uint32_t cc_floor_ms, cc_low_voltage_ms;
static float output_current_est_A;
static char cc_limit_message[24];
static char cv_status_message[32];
/* Fault evidence is captured before measurements recover after shutdown. */
static MPPT_Measurement fault_measure;
static uint8_t fault_measure_valid;
static BuckState fault_stage;
static uint16_t fault_ccr;
static uint32_t fault_ms;
static char fault_message[40];
/* Diagnostic only: preserve the original trip conditions and timings. */
typedef enum {
    ADS_DIAG_NONE = 0, ADS_DIAG_BOOT, ADS_DIAG_POINTER,
    ADS_DIAG_ERRORS, ADS_DIAG_INVALID, ADS_DIAG_STALE
} ADS_Diagnostic;
static ADS_Diagnostic ads_fault_kind;
static uint32_t ads_fault_age_ms, ads_fault_errors, ads_fault_i2c_error;
static uint8_t ads_fault_valid;
static char ads_fault_message[32];
static MPPT_UI_Data screen;
static uint32_t last_screen_ms;
static uint8_t power_service_ready, power_service_busy, display_io_failed;
static uint32_t power_service_ms;
typedef struct {
    uint8_t candidate, pressed, hold_sent;
    uint32_t changed_ms, pressed_ms, repeat_ms, count;
} ButtonTest;
static ButtonTest button_test[5];
static const uint16_t button_pin[5] = {
    GPIO_PIN_1, GPIO_PIN_15, GPIO_PIN_14, GPIO_PIN_13, GPIO_PIN_12
};
/* RAM-only bench settings, NOT a battery charging profile. */
typedef struct {
    uint16_t vout_mV, current_limit_mA, vin_min_mV, vin_max_mV;
} AppSettings;
static AppSettings app_settings = {2300U, 300U, 11500U, 12500U};
typedef enum { UI_HOME = 0, UI_CHARGE, UI_LOAD } MenuPage;
typedef enum { LOAD_AUTO = 0, LOAD_MANUAL } LoadMode;
/* Screenshot/example values only; not a validated battery charging profile.
 * These values deliberately do not replace the real buck's bench settings. */
typedef struct {
    uint16_t charge_mV, charge_mA, load_mode;
    uint16_t cut_mV, reconnect_mV, battery_sim_mV;
} SimulationSettings;
static SimulationSettings simulation = {14000U, 2000U, LOAD_AUTO, 11000U, 12000U, 12600U};
/* Field zero is reserved; charging permission belongs to the controller. */
static const uint16_t setting_low[7] = {0U, 10000U, 100U, 0U, 9000U, 10000U, 0U};
static const uint16_t setting_high[7] = {1U, 15000U, 2000U, 1U, 13000U, 14500U, 16000U};
static const uint16_t setting_step[7] = {1U, 100U, 100U, 1U, 100U, 100U, 100U};
static const char *const load_mode_name[2] = {"AUTO", "MANUAL"};
static uint8_t manual_load_requested;
static uint8_t simulated_load_on, load_recover_wait, load_cut_wait;
static uint32_t load_recover_ms, load_cut_ms;
static const char *load_reason = "WAIT";
static char load_status[32];
static uint8_t sim_badge_valid, sim_badge_previous;
static MenuPage menu_page;
static uint8_t menu_selected, menu_editing, menu_dirty, menu_frame_ready, home_redraw;
static uint16_t menu_draft;
static const char *menu_notice = "";
#define KEY_QUEUE_SIZE 32U
static uint8_t key_queue[KEY_QUEUE_SIZE], key_head, key_tail;
static uint32_t key_queue_overflows;
/* Debugger Watch: measure->adc_V[], vin_V, vout_V, ipv_A, error_count. */
const MPPT_Measurement *measure;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */
void ST7789_Service(void);
void ST7789_IOError(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* The LCD hook only queues events; the main loop processes navigation between
 * draws. Never draw or change screen state inside a driver service callback. */
static void Menu_Push(unsigned key)
{
    uint8_t next = (uint8_t)((key_head + 1U) % KEY_QUEUE_SIZE);
    if (next == key_tail) { ++key_queue_overflows; return; }
    key_queue[key_head] = (uint8_t)key;
    key_head = next;
}
static uint16_t Settings_Get(unsigned field)
{
    switch (field) {
    case 0U: return 0U;
    case 1U: return simulation.charge_mV;
    case 2U: return simulation.charge_mA;
    case 3U: return simulation.load_mode;
    case 4U: return simulation.cut_mV;
    case 5U: return simulation.reconnect_mV;
    default: return simulation.battery_sim_mV;
    }
}
static uint8_t Settings_Commit(unsigned field, uint16_t value)
{
    if (field == 0U || field >= 7U || value < setting_low[field] || value > setting_high[field]) return 0U;
    if (field == 4U && (uint32_t)value + 500U > simulation.reconnect_mV) return 0U;
    if (field == 5U && value < (uint32_t)simulation.cut_mV + 500U) return 0U;
    switch (field) {
    case 1U: simulation.charge_mV = value; break;
    case 2U: simulation.charge_mA = value; break;
    case 3U:
        if (simulation.load_mode != value) {
            /* A mode change starts from OFF; MANUAL needs a fresh BT1 press. */
            manual_load_requested = simulated_load_on = 0U;
        }
        simulation.load_mode = value; break;
    case 4U: simulation.cut_mV = value; break;
    case 5U: simulation.reconnect_mV = value; break;
    default: simulation.battery_sim_mV = value; break;
    }
    load_recover_wait = load_cut_wait = 0U;
    return 1U;
}
static void LoadSim_Task(void)
{
    uint32_t now = HAL_GetTick();
    uint16_t v = simulation.battery_sim_mV;
    /* Pure state machine: no GPIO writes and no calls into the power stage. */
    if (simulation.load_mode > LOAD_MANUAL || v < 1000U || v > 16000U ||
        (uint32_t)simulation.cut_mV + 500U > simulation.reconnect_mV) {
        manual_load_requested = 0U;
        simulated_load_on = load_recover_wait = load_cut_wait = 0U;
        load_reason = "DATA"; return;
    }
    if (simulation.load_mode == LOAD_MANUAL && !manual_load_requested) {
        simulated_load_on = load_recover_wait = load_cut_wait = 0U;
        load_reason = "USER"; return;
    }
    if (simulated_load_on) {
        load_recover_wait = 0U;
        if (v <= simulation.cut_mV) {
            if (!load_cut_wait) { load_cut_wait = 1U; load_cut_ms = now; }
            load_reason = "LOW";
            if ((uint32_t)(now - load_cut_ms) >= 300U) {
                simulated_load_on = 0U; load_cut_wait = 0U;
                /* A protected manual load never restarts without another BT1. */
                if (simulation.load_mode == LOAD_MANUAL) manual_load_requested = 0U;
            }
        } else { load_cut_wait = 0U; load_reason = "OK"; }
    } else {
        load_cut_wait = 0U;
        if (v >= simulation.reconnect_mV) {
            if (!load_recover_wait) { load_recover_wait = 1U; load_recover_ms = now; }
            load_reason = "WAIT";
            if ((uint32_t)(now - load_recover_ms) >= 1000U) {
                simulated_load_on = 1U; load_recover_wait = 0U; load_reason = "OK";
            }
        } else { load_recover_wait = 0U; load_reason = v <= simulation.cut_mV ? "LOW" : "WAIT"; }
    }
}
static void Menu_SetPage(MenuPage page)
{
    menu_page = page;
    menu_frame_ready = 0U;
    menu_dirty = 1U;
    if (page == UI_HOME) { home_redraw = 1U; sim_badge_valid = 0U; }
    else menu_notice = "";
}
static void LoadSim_DrawBadge(void)
{
    uint8_t on = simulated_load_on;
    uint16_t bg = on ? 0x1245U : 0x1106U;
    if (sim_badge_valid && sim_badge_previous == on) return;
    sim_badge_valid = 1U; sim_badge_previous = on;
    /* In UI simulation this is the configured frequency, not active PWM. */
    ST7789_DrawFilledRectangle(215, 29, 98, 15, 0x0863U);
    ST7789_WriteString(216, 32, "PWM SET", Font_7x10, 0x9DB8U, 0x0863U);
    /* Replace only the old buck-status badge in this simulation UI.
     * screen.load_on remains zero: no simulated state reaches power control. */
    ST7789_DrawFilledRectangle(215, 74, 98, 21, on ? GREEN : WHITE);
    ST7789_DrawFilledRectangle(216, 75, 96, 19, bg);
    ST7789_WriteString(222, 79, on ? "SIM LOAD ON" : "SIM LOAD OFF", Font_7x10,
                       on ? GREEN : WHITE, bg);
}
static void Menu_Key(unsigned key)
{
    unsigned field = menu_page == UI_CHARGE ? menu_selected + 1U : menu_selected + 3U;
    unsigned count = menu_page == UI_CHARGE ? 2U : 4U;
    uint16_t step = setting_step[field < 7U ? field : 0U];
    if (key >= 5U) return;
    if (menu_page == UI_HOME) {
        if (key == 4U) {
            menu_selected = menu_editing = 0U;
            menu_notice = "";
            Menu_SetPage(UI_CHARGE);
        } else if (key == 0U && simulation.load_mode == LOAD_MANUAL) {
            /* BT1 only requests a manual load; voltage protection still applies. */
            manual_load_requested = (uint8_t)!manual_load_requested;
            load_recover_wait = load_cut_wait = 0U;
        }
        return;
    }
    if (key == 3U) {
        if (menu_editing) { menu_editing = 0U; menu_notice = "CHANGE CANCELLED"; }
    } else if (key == 4U) {
        if (menu_editing) menu_notice = "BT1 SAVE / BT4 CANCEL";
        else { menu_selected = 0U; Menu_SetPage(menu_page == UI_CHARGE ? UI_LOAD : UI_HOME); }
    } else if (key == 0U) {
        if (!menu_editing) {
            menu_editing = 1U;
            menu_draft = Settings_Get(field);
            menu_notice = "EDIT: BT2 + / BT3 -";
        } else if (Settings_Commit(field, menu_draft)) {
            menu_editing = 0U;
            menu_notice = "";
        } else menu_notice = "RECONNECT >= CUT+0.5V";
    } else if (menu_editing) {
        if (key == 1U && menu_draft <= setting_high[field] - step) menu_draft += step;
        if (key == 2U && menu_draft >= setting_low[field] + step) menu_draft -= step;
        menu_notice = "EDIT: BT2 + / BT3 -";
    } else {
        menu_selected = key == 1U ? (uint8_t)((menu_selected + count - 1U) % count) :
                                   (uint8_t)((menu_selected + 1U) % count);
        menu_notice = "";
    }
    menu_dirty = 1U;
}
static void Menu_Task(void)
{
    unsigned n = 0U;
    while (key_tail != key_head && n++ < KEY_QUEUE_SIZE) {
        unsigned key = key_queue[key_tail];
        key_tail = (uint8_t)((key_tail + 1U) % KEY_QUEUE_SIZE);
        Menu_Key(key);
    }
}
static void Settings_Draw(void)
{
    static const char *const labels[7] = {"", "CHARGE VOLTAGE", "CHARGE I MAX",
        "LOAD MODE", "CUT-OFF VOLT", "RECONNECT VOLT", "VBAT SIM"};
    unsigned count = menu_page == UI_CHARGE ? 2U : 4U;
    unsigned i;
    char value[24];
    if (!menu_dirty) return;
    menu_dirty = 0U;
    if (!menu_frame_ready) {
        ST7789_Fill_Color(BLACK);
        ST7789_WriteString(45, 6, "CHARGE", Font_11x18,
                           menu_page == UI_CHARGE ? GREEN : WHITE, BLACK);
        ST7789_WriteString(225, 6, "LOAD", Font_11x18,
                           menu_page == UI_LOAD ? GREEN : WHITE, BLACK);
        ST7789_WriteString(8, 204, "BT1 OK  BT2 UP/+  BT3 DOWN/-", Font_7x10, WHITE, BLACK);
        ST7789_WriteString(8, 222, "BT4 CANCEL       BT5 TAB", Font_7x10, WHITE, BLACK);
        menu_frame_ready = 1U;
    }
    for (i = 0; i < count; ++i) {
        unsigned field = menu_page == UI_CHARGE ? i + 1U : i + 3U;
        uint16_t y = (uint16_t)(49U + i * 31U);
        uint16_t bg = i == menu_selected ? (menu_editing ? 0x6200U : 0x0193U) : BLACK;
        uint16_t v = menu_editing && i == menu_selected ? menu_draft : Settings_Get(field);
        ST7789_DrawFilledRectangle(6, y, 308, 27, bg);
        ST7789_WriteString(14, y + 8U, labels[field], Font_7x10, WHITE, bg);
        if (field == 3U) (void)snprintf(value, sizeof(value), "%s", v <= LOAD_MANUAL ? load_mode_name[v] : "ERR");
        else if (field == 2U) (void)snprintf(value, sizeof(value), "%u.%02u A", (unsigned)(v / 1000U),
                                         (unsigned)((v % 1000U) / 10U));
        else (void)snprintf(value, sizeof(value), "%u.%02u V", (unsigned)(v / 1000U),
                           (unsigned)((v % 1000U) / 10U));
        ST7789_WriteString(202, y + 4U, value, Font_11x18, WHITE, bg);
    }
    ST7789_DrawFilledRectangle(6, 178, 308, 20, BLACK);
    ST7789_WriteString(8, 182, menu_notice, Font_7x10, CYAN, BLACK);
}
static void Buttons_Init(void)
{
    uint32_t now = HAL_GetTick();
    unsigned i;
    for (i = 0; i < 5U; ++i) {
        button_test[i].candidate = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, button_pin[i]) == GPIO_PIN_RESET);
        button_test[i].pressed = button_test[i].hold_sent = 0U;
        button_test[i].count = 0U;
        button_test[i].changed_ms = now;
    }
    key_head = key_tail = menu_selected = menu_editing = 0U;
    key_queue_overflows = 0U;
    manual_load_requested = simulated_load_on = load_recover_wait = load_cut_wait = 0U;
    load_reason = "WAIT";
    menu_notice = "";
    Menu_SetPage(UI_HOME);
}
static void Buttons_Event(unsigned index, const char *event)
{
    if (event[0] == 'P' || (event[0] == 'H' && (index == 1U || index == 2U))) Menu_Push(index);
}
static void Buttons_Task(void)
{
    uint32_t now = HAL_GetTick();
    unsigned i;
    for (i = 0; i < 5U; ++i) {
        ButtonTest *b = &button_test[i];
        uint8_t raw = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, button_pin[i]) == GPIO_PIN_RESET);
        if (raw != b->candidate) { b->candidate = raw; b->changed_ms = now; }
        if (b->candidate != b->pressed &&
            (uint32_t)(now - b->changed_ms) >= BUTTON_DEBOUNCE_MS) {
            b->pressed = b->candidate;
            if (b->pressed) {
                if (b->count != UINT32_MAX) ++b->count;
                b->pressed_ms = now;
                b->repeat_ms = now;
                b->hold_sent = 0U;
                Buttons_Event(i, "PRESS");
            } else Buttons_Event(i, "RELEASE");
        }
        if (b->pressed && b->candidate && !b->hold_sent &&
            (uint32_t)(now - b->pressed_ms) >= BUTTON_HOLD_MS) {
            b->hold_sent = 1U;
            b->repeat_ms = now;
            Buttons_Event(i, "HOLD");
        } else if (b->pressed && b->candidate && b->hold_sent && (i == 1U || i == 2U) &&
                   (uint32_t)(now - b->repeat_ms) >= BUTTON_REPEAT_MS) {
            b->repeat_ms = now;
            Menu_Push(i);
        }
    }
}
static float Buck_CurrentForRelay(float library_current, uint8_t relay_on)
{
    float zero = relay_on ? BUCK_ACS_ZERO_ON_V : BUCK_ACS_ZERO_OFF_V;
    /* Preserve measured load current; shift the fixed calibration origin only.
     * No clamp of negative values and no automatic zero-current assumption.
     */
    return library_current + MPPT_CURRENT_SIGN *
        (MPPT_CURRENT_ZERO_V - zero) / MPPT_CURRENT_V_PER_A;
}
static float Buck_CurrentA(void)
{
    return Buck_CurrentForRelay(measure->ipv_A, relay_commanded_on);
}
static void Buck_CVStatus(const char *phase)
{
    uint32_t mv = (uint32_t)(cv_target_V * 1000.0f + 0.5f);
    (void)snprintf(cv_status_message, sizeof(cv_status_message),
        "CV %lu.%02luV | %s", (unsigned long)(mv / 1000U),
        (unsigned long)((mv % 1000U) / 10U), phase);
    buck_message = cv_status_message;
}
/* SD first, then timer OFF / PA8 GPIO LOW, then relay OFF.
 * Also usable before TIM1 initialization, from Error_Handler.
 */
static void Power_Off(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(BUCK_SD_GPIO_Port,
                     BUCK_SD_Pin, GPIO_PIN_RESET);
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        TIM1->CCER &= ~TIM_CCER_CC1E;
        TIM1->CR1 &= ~TIM_CR1_CEN;
        TIM1->CCR1 = 0U;
    }
    HAL_GPIO_WritePin(BUCK_IN_GPIO_Port,
                     BUCK_IN_Pin, GPIO_PIN_RESET);
    gpio.Pin = BUCK_IN_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BUCK_IN_GPIO_Port, &gpio);
    HAL_GPIO_WritePin(BCCU_GPIO_Port,
                     BCCU_Pin, GPIO_PIN_RESET);
    relay_commanded_on = 0U;
}
static uint8_t Buck_DataFresh(uint32_t now);
static void Buck_Fault(const char *reason)
{
    uint8_t relay_at_fault = relay_commanded_on;
    /* Shutdown has priority over diagnostic formatting/copies. */
    Power_Off();
    fault_stage = buck_state;
    fault_ccr = buck_ccr;
    fault_ms = HAL_GetTick();
    fault_measure_valid = Buck_DataFresh(fault_ms);
    if (measure != 0) {
        fault_measure = *measure;
        fault_measure.ipv_A = Buck_CurrentForRelay(measure->ipv_A, relay_at_fault);
        fault_measure.ppv_W = fault_measure.vin_V * fault_measure.ipv_A;
    }
    buck_ccr = 0U;
    buck_message = reason;
    buck_state = BUCK_FAULT; /* Latched until MCU reset/power cycle. */
}
static uint8_t Buck_DataFresh(uint32_t now)
{
    return (uint8_t)(measure != 0 && measure->valid &&
        (uint32_t)(now - measure->updated_ms) <= BUCK_DATA_MAX_AGE_MS);
}
static void Buck_FaultADS(ADS_Diagnostic kind)
{
    static const char *const stage_name[] = {"BOOT", "RELAY", "RAMP", "HOLD", "FAULT"};
    const char *code;
    /* Buck_Fault disables SD/PWM/relay BEFORE copying or formatting evidence. */
    Buck_Fault("ADS FAULT | OFF");
    ads_fault_kind = kind;
    ads_fault_age_ms = measure != 0 ?
        (uint32_t)(fault_ms - fault_measure.updated_ms) : 0U;
    ads_fault_errors = measure != 0 ? fault_measure.error_count : 0U;
    ads_fault_valid = measure != 0 ? fault_measure.valid : 0U;
    ads_fault_i2c_error = hi2c1.ErrorCode;
    code = kind == ADS_DIAG_BOOT ? "NEW" :
           kind == ADS_DIAG_POINTER ? "PTR" :
           kind == ADS_DIAG_ERRORS ? "ERR" :
           kind == ADS_DIAG_INVALID ? "BAD" : "OLD";
    /* At most 19 characters: fits mppt_ui.c's existing status field. */
    (void)snprintf(ads_fault_message, sizeof(ads_fault_message),
        "ADS %s %s | OFF", code,
        (unsigned)fault_stage < 5U ? stage_name[fault_stage] : "UNK");
    buck_message = ads_fault_message;
}
static void Buck_FaultADSData(void)
{
    if (measure == 0) Buck_FaultADS(ADS_DIAG_POINTER);
    else if (measure->error_count != last_ads_errors) Buck_FaultADS(ADS_DIAG_ERRORS);
    else if (!measure->valid) Buck_FaultADS(ADS_DIAG_INVALID);
    else Buck_FaultADS(ADS_DIAG_STALE);
}
static float Buck_RawVin(void)
{
    return measure->adc_V[MPPT_ADS_VIN_CH] * MPPT_VIN_RATIO;
}
static float Buck_RawVout(void)
{
    return measure->adc_V[MPPT_ADS_VOUT_CH] * MPPT_VOUT_RATIO;
}
/* Replace this data-source function when the second ACS is fitted.
 * Keep signed current: never hide reverse current by clamping it to zero.
 * Caller supplies corrected Iin, not the UI's small-current display clamp. */
static uint8_t Buck_GetOutputCurrent(const MPPT_Measurement *m, float iin,
                                    float *iout, float *power)
{
    float vin, vout, p, i;
    if (m == 0 || !m->valid || iout == 0 || power == 0) return 0U;
    vin = m->adc_V[MPPT_ADS_VIN_CH] * MPPT_VIN_RATIO;
    vout = m->adc_V[MPPT_ADS_VOUT_CH] * MPPT_VOUT_RATIO;
    if (!(vin >= BUCK_VIN_RUN_MIN_V && vin <= BUCK_VIN_RUN_MAX_V &&
          vout >= CC_EST_MIN_VOUT_V && vout <= BUCK_VOUT_RUN_MAX_V &&
          iin >= -BUCK_CURRENT_LIMIT_A && iin <= BUCK_CURRENT_LIMIT_A)) return 0U;
    p = vin * iin;
    i = p / vout;
    if (!(i >= -20.0f && i <= 20.0f)) return 0U;
    *iout = i; *power = p;
    return 1U;
}
static uint8_t Buck_CurrentReady(void)
{
    float zero = relay_commanded_on ? BUCK_ACS_ZERO_ON_V : BUCK_ACS_ZERO_OFF_V;
    float raw_current = MPPT_CURRENT_SIGN *
        (measure->adc_V[MPPT_ADS_CURRENT_CH] - zero) /
        MPPT_CURRENT_V_PER_A;
    float current = Buck_CurrentA();
    /* No auto-zero and no larger current limit. Both raw and filtered
     * measurements must qualify before allowing any PWM.
     */
    return (uint8_t)(raw_current >= -BUCK_CURRENT_LIMIT_A &&
        raw_current <= BUCK_CURRENT_LIMIT_A &&
        current >= -BUCK_CURRENT_LIMIT_A &&
        current <= BUCK_CURRENT_LIMIT_A);
}
static uint8_t Buck_VinStartOK(void)
{
    float v = Buck_RawVin();
    return (uint8_t)(v >= BUCK_VIN_START_MIN_V && v <= BUCK_VIN_START_MAX_V &&
        measure->vin_V >= BUCK_VIN_START_MIN_V && measure->vin_V <= BUCK_VIN_START_MAX_V);
}
static uint8_t Buck_CheckLimits(void)
{
    float vin = Buck_RawVin(), vout = Buck_RawVout(), current = Buck_CurrentA();
    /* Positive range checks reject NaN too; V channels are unfiltered. */
    if (!(vin >= BUCK_VIN_RUN_MIN_V && vin <= BUCK_VIN_RUN_MAX_V)) {
        Buck_Fault("FAULT VIN | OFF"); return 0U;
    }
    if (!(vout >= -0.1f && vout <= BUCK_VOUT_RUN_MAX_V)) {
        Buck_Fault("FAULT VOUT | OFF"); return 0U;
    }
    /* Filtered PV current: slow supervisory check, NOT a fast current trip. */
    if (!(current >= -BUCK_CURRENT_LIMIT_A && current <= BUCK_CURRENT_LIMIT_A)) {
        Buck_Fault(buck_state == BUCK_RELAY_SETTLE ? "IPV RELAY | OFF" :
                   buck_state == BUCK_RAMP ? "IPV RAMP | OFF" :
                   "IPV RUN | OFF");
        return 0U;
    }
    return 1U;
}
static void Buck_StartPWM(void)
{
    GPIO_InitTypeDef gpio = {0};
    /* Relay settled; SD stays LOW while timer is prepared at zero compare. */
    HAL_GPIO_WritePin(BUCK_SD_GPIO_Port, BUCK_SD_Pin, GPIO_PIN_RESET);
    __HAL_TIM_DISABLE(&htim1);
    __HAL_TIM_MOE_DISABLE(&htim1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);
    htim1.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    gpio.Pin = BUCK_IN_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(BUCK_IN_GPIO_Port, &gpio);
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Buck_Fault("FAULT TIMER | OFF"); return;
    }
    /* CCR=0: IN LOW. Enabling SD turns Q3 ON to charge bootstrap.
     * Only for a discharged output with NO battery/external source.
     * No TFT/ADS calls during this bounded 2 ms interval.
     */
    HAL_GPIO_WritePin(BUCK_SD_GPIO_Port, BUCK_SD_Pin, GPIO_PIN_SET);
    HAL_Delay(2U);
    buck_ccr = BUCK_INITIAL_CCR;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, buck_ccr);
    cv_reference_V = 0.6f;
    cv_target_V = CV_LOW_V;
    cv_phase = 0U;
    cv_good = cv_limited = cv_tracking_high = 0U;
    cc_active = cc_floor = cc_low_voltage = 0U;
    output_current_est_A = 0.0f;
    cv_sample_ms = measure->updated_ms;
    cv_control_ms = cv_phase_ms = HAL_GetTick();
    buck_state = BUCK_RAMP;
    Buck_CVStatus("RAMP");
}
static void Buck_VoltageTask(uint32_t now)
{
    float vout, error, target_error, estimated_power;
    uint8_t at_target;
    /* No catch-up bursts: update at most once per NEW complete ADC scan and
     * once per 50 ms. Raw A0 avoids the measurement display EMA's extra lag.
     */
    if (measure->updated_ms == cv_sample_ms ||
        (uint32_t)(now - cv_control_ms) < CV_PERIOD_MS) return;
    cv_sample_ms = measure->updated_ms;
    cv_control_ms = now;
    vout = Buck_RawVout();
    /* Do not divide by a near-zero output or increase duty blindly. Initial
     * 5% duty must establish a measurable output within this bounded interval. */
    if (!Buck_GetOutputCurrent(measure, Buck_CurrentA(),
                               &output_current_est_A, &estimated_power)) {
        if (!(vout >= -0.1f && vout < CC_EST_MIN_VOUT_V)) {
            Buck_Fault("FAULT IEST | OFF"); return;
        }
        if (!cc_low_voltage) { cc_low_voltage = 1U; cc_low_voltage_ms = now; }
        buck_ccr = BUCK_INITIAL_CCR;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, buck_ccr);
        cv_good = cv_limited = cc_active = cc_floor = 0U;
        buck_state = BUCK_RAMP;
        buck_message = "WAIT IEST | PWM";
        if ((uint32_t)(now - cc_low_voltage_ms) >= CC_EST_START_TIMEOUT_MS)
            Buck_Fault("IEST LOW V | OFF");
        return;
    }
    cc_low_voltage = 0U;
    cc_active = (uint8_t)(output_current_est_A > CC_EST_LIMIT_A ||
        (cc_active && output_current_est_A > CC_EST_LIMIT_A - CC_EST_HYST_A));
    /* Voltage overshoot still has priority during current limiting. */
    if (!cc_active && cv_reference_V < cv_target_V) {
        cv_reference_V += CV_REF_STEP_V;
        if (cv_reference_V > cv_target_V) cv_reference_V = cv_target_V;
    }
    /* Sustained output above the reference is a fault, even below 3 V. */
    if (vout > cv_reference_V + CV_TRACK_MARGIN_V) {
        if (!cv_tracking_high) { cv_tracking_high = 1U; cv_track_ms = now; }
        if ((uint32_t)(now - cv_track_ms) >= CV_TRACK_TRIP_MS) {
            Buck_Fault("CV OVERSHOOT | OFF"); return;
        }
    } else cv_tracking_high = 0U;
    if (cc_active) {
        if (buck_ccr > BUCK_INITIAL_CCR) {
            buck_ccr = (uint16_t)(buck_ccr - CV_CCR_STEP);
            if (buck_ccr < BUCK_INITIAL_CCR) buck_ccr = BUCK_INITIAL_CCR;
        }
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, buck_ccr);
        if (buck_ccr == BUCK_INITIAL_CCR) {
            if (!cc_floor) { cc_floor = 1U; cc_floor_ms = now; }
            if ((uint32_t)(now - cc_floor_ms) >= CC_EST_FLOOR_TIMEOUT_MS) {
                Buck_Fault("CC FLOOR | OFF"); return;
            }
        } else cc_floor = 0U;
        /* A normal CC interval may stay below the voltage target. Do not
         * advance the 1.5->2.3 V sequence or treat this as a CV timeout. */
        buck_state = BUCK_RAMP;
        cv_good = cv_limited = 0U;
        cv_hold_ms = cv_phase_ms = now;
        (void)snprintf(cc_limit_message, sizeof(cc_limit_message),
            "CC~%lumA | LIMIT", (unsigned long)CC_EST_LIMIT_MA);
        buck_message = cc_limit_message;
        return;
    }
    cc_floor = 0U;
    if (buck_state == BUCK_RAMP)
        Buck_CVStatus("RAMP");
    error = cv_reference_V - vout;
    if (error > CV_DEADBAND_V) {
        if (buck_ccr < BUCK_MAX_CCR) {
            buck_ccr = (uint16_t)(buck_ccr + CV_CCR_STEP);
            if (buck_ccr > BUCK_MAX_CCR) buck_ccr = BUCK_MAX_CCR;
        }
    } else if (error < -CV_DEADBAND_V) {
        if (buck_ccr > BUCK_INITIAL_CCR) {
            buck_ccr = (uint16_t)(buck_ccr - CV_CCR_STEP);
            if (buck_ccr < BUCK_INITIAL_CCR) buck_ccr = BUCK_INITIAL_CCR;
        }
    }
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, buck_ccr);
    /* A missing/wrong voltage reading must not drive duty upward forever.
     * A measured 20% ceiling may prevent reaching 2.30 V; stop and report it
     * rather than raising the ceiling automatically.
     */
    if ((buck_ccr == BUCK_MAX_CCR && error > CV_STABLE_BAND_V) ||
        (buck_ccr == BUCK_INITIAL_CCR && error < -CV_STABLE_BAND_V)) {
        if (!cv_limited) { cv_limited = 1U; cv_limit_ms = now; }
        if ((uint32_t)(now - cv_limit_ms) >= CV_LIMIT_TIMEOUT_MS) {
            Buck_Fault("CV DUTY LIMIT | OFF"); return;
        }
    } else cv_limited = 0U;
    target_error = vout - cv_target_V;
    at_target = (uint8_t)(cv_reference_V >= cv_target_V &&
        target_error >= -CV_STABLE_BAND_V && target_error <= CV_STABLE_BAND_V);
    if (buck_state == BUCK_RAMP) {
        if (!at_target) cv_good = 0U;
        else {
            if (!cv_good) { cv_good = 1U; cv_good_ms = now; }
            if ((uint32_t)(now - cv_good_ms) >= CV_STABLE_MS) {
                buck_state = BUCK_RUNNING;
                cv_hold_ms = now;
                Buck_CVStatus("HOLD");
            }
        }
        if (buck_state == BUCK_RAMP &&
            (uint32_t)(now - cv_phase_ms) >= CV_REACH_TIMEOUT_MS) {
            Buck_Fault("CV TIMEOUT | OFF"); return;
        }
    } else {
        /* Leaving the qualified band requires requalification. The low
         * stage's 15 s hold must be continuous before the one-time step up.
         */
        if (!at_target) {
            buck_state = BUCK_RAMP;
            cv_phase_ms = now;
            cv_good = 0U;
            Buck_CVStatus("RAMP");
        } else if (!cv_phase && (uint32_t)(now - cv_hold_ms) >= CV_LOW_HOLD_MS) {
            cv_phase = 1U;
            cv_target_V = CV_HIGH_V;
            cv_phase_ms = now;
            cv_good = cv_limited = cv_tracking_high = 0U;
            buck_state = BUCK_RAMP;
            Buck_CVStatus("RAMP");
        }
    }
}
static void Buck_Task(void)
{
    uint32_t now = HAL_GetTick();
    float vin, delta;
    uint8_t fresh;
    if (!BUCK_TEST_ENABLE) return;
    if (buck_state == BUCK_FAULT) return;
    fresh = Buck_DataFresh(now);
    if (buck_state != BUCK_WAIT_POWER) {
        if (!fresh || measure->error_count != last_ads_errors) {
            Buck_FaultADSData(); return;
        }
        /* Relay settling has its own bounded qualification below.
         * Never enable SD/PWM while waiting for its current reading.
         * Run-time current protection is unchanged.
         */
        if ((buck_state == BUCK_RAMP || buck_state == BUCK_RUNNING) &&
            !Buck_CheckLimits()) return;
    }
    switch (buck_state) {
    case BUCK_WAIT_POWER:
        if (fresh) ads_seen = 1U;
        if (!ads_seen && (uint32_t)(now - boot_ms) >= BUCK_ADS_TIMEOUT_MS) {
            Buck_FaultADS(ADS_DIAG_BOOT); return;
        }
        if (ads_seen && !fresh) { Buck_FaultADSData(); return; }
        if (!fresh) { vin_stable = 0U; break; }
        if (measure->error_count != last_ads_errors) {
            Buck_FaultADSData(); return;
        }
        /* An unloaded output capacitor can retain or acquire a small voltage
         * during reset.  Keep every power command OFF and wait for it to fall
         * below the pre-start threshold. A voltage above the 3 V bench limit
         * is treated as an external/live output and latches a fault.
         */
        if (!(Buck_RawVout() >= -0.1f && Buck_RawVout() <= BUCK_VOUT_RUN_MAX_V)) {
            Buck_Fault("OUTPUT LIVE | OFF"); return;
        }
        if (Buck_RawVout() > BUCK_VOUT_BEFORE_ON_V) {
            vin_stable = 0U;
            buck_message = "WAIT VOUT | OFF";
            break;
        }
        if (!Buck_CurrentReady()) {
            /* Relay is still OFF, so this can be ACS712 startup settling.
             * Stay safely OFF and restart the qualification interval.
             * Once the relay closes, Buck_CheckLimits() still latches a fault.
             */
            vin_stable = 0U;
            buck_message = "WAIT CURRENT | OFF";
            break;
        }
        if (!Buck_VinStartOK()) {
            vin_stable = 0U;
            buck_message = "WAIT VIN | OFF";
            break;
        }
        vin = Buck_RawVin();
        delta = vin - vin_reference;
        if (!vin_stable || delta > BUCK_VIN_DRIFT_MAX_V || delta < -BUCK_VIN_DRIFT_MAX_V) {
            vin_reference = vin;
            stable_ms = now;
            vin_stable = 1U;
        }
        buck_message = "WAIT STABLE | OFF";
        if ((uint32_t)(now - boot_ms) >= BUCK_POWER_WAIT_MS &&
            (uint32_t)(now - stable_ms) >= BUCK_VIN_STABLE_MS) {
            HAL_GPIO_WritePin(BCCU_GPIO_Port, BCCU_Pin, GPIO_PIN_SET);
            relay_commanded_on = 1U;
            state_ms = HAL_GetTick();
            relay_sample_ms = measure->updated_ms;
            relay_good = 0U;
            buck_state = BUCK_RELAY_SETTLE;
            buck_message = "RELAY WAIT | OFF";
        }
        break;
    case BUCK_RELAY_SETTLE:
        /* PA8 stays GPIO LOW, TIM1 stopped and SD LOW throughout this state.
         * The relay edge can capacitively lift the unloaded output for a short
         * time.  OUTPUT LIVE was already checked before the relay was closed,
         * so use the normal 2 V bench limit here instead of the 0.2 V
         * pre-start limit.
         * Current outside the test window blocks startup and may only wait
         * up to BUCK_RELAY_TIMEOUT_MS, never indefinitely with relay ON.
         */
        if (!Buck_VinStartOK()) { Buck_Fault("FAULT VIN | OFF"); return; }
        if (!(Buck_RawVout() >= -0.1f && Buck_RawVout() <= BUCK_VOUT_MAX_V)) {
            Buck_Fault("FAULT VOUT | OFF"); return;
        }
        if ((uint32_t)(now - state_ms) >= BUCK_RELAY_TIMEOUT_MS) {
            Buck_Fault(Buck_CurrentReady() ? "RELAY UNSTABLE | OFF" :
                                           "IPV RELAY | OFF");
            return;
        }
        if ((uint32_t)(now - state_ms) < BUCK_RELAY_WAIT_MS) break;
        /* Only qualify newly published scans, not repeated reads of one scan. */
        if (measure->updated_ms == relay_sample_ms) break;
        relay_sample_ms = measure->updated_ms;
        if (!Buck_CurrentReady()) {
            relay_good = 0U;
            buck_message = "RELAY I WAIT | OFF";
            break;
        }
        vin = Buck_RawVin();
        delta = vin - relay_vin_reference;
        if (!relay_good || delta > BUCK_VIN_DRIFT_MAX_V ||
                           delta < -BUCK_VIN_DRIFT_MAX_V) {
            relay_vin_reference = vin;
            relay_good_ms = now;
            relay_good = 1U;
        }
        buck_message = "RELAY QUALIFY | OFF";
        if ((uint32_t)(now - relay_good_ms) >= BUCK_RELAY_STABLE_MS) {
            Buck_StartPWM();
        }
        break;
    case BUCK_RAMP:
    case BUCK_RUNNING:
        Buck_VoltageTask(now);
        break;
    default: Buck_Fault("FAULT STATE | OFF"); break;
    }
}
/* Main-context cooperative service, called by the LCD driver between bounded
 * SPI transfers with CS released. Never draw the TFT from these callbacks.
 * Check old data BEFORE polling ADS so a real missed deadline is not hidden. */
void ST7789_Service(void)
{
    uint32_t now = HAL_GetTick();
    if (!power_service_ready || power_service_busy ||
        (uint32_t)(now - power_service_ms) < 2U) return;
    power_service_busy = 1U;
    power_service_ms = now;
    if (BUTTON_UI_ENABLE) { Buttons_Task(); LoadSim_Task(); }
    Buck_Task();
    MPPT_Measure_Task();
    Buck_Task();
    power_service_busy = 0U;
}
void ST7789_IOError(void)
{
    display_io_failed = 1U;
    if (power_service_ready && buck_state != BUCK_FAULT)
        Buck_Fault("FAULT TFT | OFF");
}
static int32_t milli(float v)
{
    return (int32_t)(v * 1000.0f + (v >= 0.0f ? 0.5f : -0.5f));
}
static void UpdateScreen(void)
{
    float displayed_iout, displayed_power, displayed_iin;
    uint8_t output_was_running;
    const MPPT_Measurement *display_measure = measure;
    uint8_t display_valid = Buck_DataFresh(HAL_GetTick());
    if (BUTTON_UI_ENABLE) {
        if (menu_page != UI_HOME) { Settings_Draw(); return; }
        if (home_redraw) { home_redraw = 0U; MPPT_UI_Init(); }
    }
    if (buck_state == BUCK_FAULT) {
        /* Never display recovered/live samples as if they were trip evidence. */
        display_measure = &fault_measure;
        display_valid = fault_measure_valid;
    }
    screen.total_energy_Wh = MPPT_UI_U32_NA;
    screen.switching_frequency_Hz =
        (buck_state == BUCK_RAMP || buck_state == BUCK_RUNNING) ? BUCK_PWM_HZ : MPPT_UI_U32_NA;
    if (BUTTON_UI_ENABLE) screen.switching_frequency_Hz = BUCK_PWM_HZ;
    screen.battery_current_mA = MPPT_UI_I32_NA;
    screen.battery_power_mW = MPPT_UI_I32_NA;
    screen.ip_address = "--";
    screen.wifi_connected = screen.demo = 0;
    if (BUTTON_UI_ENABLE) screen.demo = 1U;
    screen.load_on = (uint8_t)(buck_state == BUCK_RAMP || buck_state == BUCK_RUNNING);
    output_was_running = buck_state == BUCK_FAULT ?
        (uint8_t)(fault_stage == BUCK_RAMP || fault_stage == BUCK_RUNNING) : screen.load_on;
    if (display_valid) {
        screen.pv_voltage_mV = (uint32_t)milli(display_measure->vin_V);
        screen.battery_voltage_mV = (uint32_t)milli(display_measure->vout_V);
        displayed_iin = display_measure == &fault_measure ?
            fault_measure.ipv_A : Buck_CurrentA();
        screen.pv_current_mA = milli(displayed_iin);
        if (output_was_running && Buck_GetOutputCurrent(display_measure, displayed_iin,
                                                       &displayed_iout, &displayed_power)) {
            screen.battery_current_mA = milli(displayed_iout);
            screen.battery_power_mW = milli(displayed_power);
        }

				if ((screen.pv_current_mA > -30) &&
						(screen.pv_current_mA < 30))
				{
						screen.pv_current_mA = 0;
				}

				screen.pv_power_mW =
						(int32_t)(((int64_t)screen.pv_voltage_mV * screen.pv_current_mA) / 1000);
    } else {
        screen.pv_voltage_mV = screen.battery_voltage_mV = MPPT_UI_U32_NA;
        screen.pv_current_mA = screen.pv_power_mW = MPPT_UI_I32_NA;
    }
    screen.date_time = buck_message;
    if (BUTTON_UI_ENABLE && buck_state != BUCK_FAULT) {
        (void)snprintf(load_status, sizeof(load_status), "SIM %s:%s %s",
            simulation.load_mode <= LOAD_MANUAL ? load_mode_name[simulation.load_mode] : "ERR",
            simulated_load_on ? "ON" : "OFF", load_reason);
        screen.date_time = load_status;
        /* BAT voltage is explicitly simulated (VBAT SIM), not the ADC input.
         * Never invent simulated current/power or reuse real power-stage ON. */
        screen.battery_voltage_mV = simulation.battery_sim_mV;
        screen.battery_current_mA = screen.battery_power_mW = MPPT_UI_I32_NA;
    }
    if (buck_state == BUCK_FAULT && ads_fault_kind != ADS_DIAG_NONE) {
        uint32_t page = (uint32_t)(HAL_GetTick() - fault_ms) / 2000U % 4U;
        /* Always cycle diagnostic pages, even if the failed ADC was invalid.
         * All values are frozen; they cannot be overwritten by ADS recovery.
         * Keep every page <=19 characters for the unchanged TFT UI. */
        if (page == 1U) {
            (void)snprintf(fault_message, sizeof(fault_message),
                "AGE:%lums V:%u",
                (unsigned long)(ads_fault_age_ms > 999999U ? 999999U : ads_fault_age_ms),
                (unsigned)ads_fault_valid);
            screen.date_time = fault_message;
        } else if (page == 2U) {
            (void)snprintf(fault_message, sizeof(fault_message),
                "I2C:0x%08lX", (unsigned long)ads_fault_i2c_error);
            screen.date_time = fault_message;
        } else if (page == 3U) {
            (void)snprintf(fault_message, sizeof(fault_message),
                "ADC ERR:%lu V:%u",
                (unsigned long)(ads_fault_errors > 999999U ? 999999U : ads_fault_errors),
                (unsigned)ads_fault_valid);
            screen.date_time = fault_message;
        }
    } else if (buck_state == BUCK_FAULT && fault_measure_valid) {
        /* Alternate stage label and actual current sample used by the trip.
         * No float printf support needed on Keil. Frozen panels are TRIP data.
         */
        if (((HAL_GetTick() / 2000U) % 3U) == 1U) {
            (void)snprintf(fault_message, sizeof(fault_message),
                "TRIP I:%ldmA | OFF", (long)milli(fault_measure.ipv_A));
            screen.date_time = fault_message;
        } else if (((HAL_GetTick() / 2000U) % 3U) == 2U) {
            (void)snprintf(fault_message, sizeof(fault_message),
                "TRIP A2:%ldmV", (long)milli(fault_measure.adc_V[MPPT_ADS_CURRENT_CH]));
            screen.date_time = fault_message;
        }
    }
    MPPT_UI_SetWarning((uint8_t)(buck_state == BUCK_FAULT));
    MPPT_UI_Draw(&screen);
    if (BUTTON_UI_ENABLE && buck_state != BUCK_FAULT) LoadSim_DrawBadge();
}



/* Step 1: initialize only the shutdown controls, never enable PWM.
 * Called before HSE startup; repeated writes do not change the pin mode.
 * Kept in USER CODE so CubeMX regeneration preserves this setup. */
static void Power_SafeInit(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    Power_Off();
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_8;
    HAL_GPIO_Init(GPIOA, &gpio);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
Power_SafeInit();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
	/* USER CODE BEGIN 2 */
    Power_Off();
    if (BUTTON_UI_ENABLE) Buttons_Init();
    /* Verify the rewired board and timer assumptions before allowing startup. */
    if (BUCK_IN_GPIO_Port != GPIOA || BUCK_IN_Pin != GPIO_PIN_8 ||
        BUCK_SD_GPIO_Port != GPIOB || BUCK_SD_Pin != GPIO_PIN_11 ||
        BCCU_GPIO_Port != GPIOB || BCCU_Pin != GPIO_PIN_10 ||
        HAL_RCC_GetPCLK2Freq() != 72000000U ||
        htim1.Instance->PSC != 0U || htim1.Instance->ARR != 1439U) {
        Error_Handler();
    }
    ST7789_Init();
    if (!BUTTON_UI_ENABLE) MPPT_UI_Init();
    MPPT_Measure_Init(&hi2c1);
    measure = MPPT_Measure_Get();
    last_ads_errors = measure->error_count;
    boot_ms = HAL_GetTick(); /* Full wait starts AFTER display initialization. */
    buck_state = BUCK_WAIT_POWER;
    buck_message = BUCK_TEST_ENABLE ? "WAIT POWER | OFF" : "TFT TEST | BUCK OFF";
    UpdateScreen();
    last_screen_ms = HAL_GetTick();
    power_service_ms = last_screen_ms;
    power_service_ready = 1U; /* Startup LCD/reset work has finished. */
    if (display_io_failed) Buck_Fault("FAULT TFT | OFF");
	/* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (BUTTON_UI_ENABLE) { Buttons_Task(); Menu_Task(); LoadSim_Task(); }
    Buck_Task();
    MPPT_Measure_Task();
    Buck_Task();
    if ((uint32_t)(HAL_GetTick() - last_screen_ms) >= 200U) {
        last_screen_ms = HAL_GetTick();
        /* Show the CV reference phase during its slow ramp too. */
        if (buck_state != BUCK_RELAY_SETTLE) {
            UpdateScreen();
        }
    }
    if ((!BUTTON_UI_ENABLE || menu_page == UI_HOME) && buck_state != BUCK_RELAY_SETTLE) {
        MPPT_UI_Tick();
    }
    Buck_Task(); /* Check freshness again after blocking display work. */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1439;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, TFT_DC_Pin|TFT_RST_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, TFT_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, BCCU_Pin|BUCK_SD_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : TFT_DC_Pin TFT_RST_Pin TFT_CS_Pin */
  GPIO_InitStruct.Pin = TFT_DC_Pin|TFT_RST_Pin|TFT_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : BCCU_Pin BUCK_SD_Pin */
  GPIO_InitStruct.Pin = BCCU_Pin|BUCK_SD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  if (BUTTON_UI_ENABLE) {
    GPIO_InitStruct.Pin = GPIO_PIN_1 | GPIO_PIN_12 | GPIO_PIN_13 |
                          GPIO_PIN_14 | GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
Power_Off();
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */



