#include "app_work.h"

#include "sys_config.h"
#include "app_nfc.h"
#include "app_ui.h"
#include "error_state.h"
#if FEATURE_LIGHT_SENSOR_ADC
#include "bsp_adc.h"
#endif

extern volatile uint32_t sys_tick_1ms;

App_Work_Status_t g_app_work_status = {
    APP_WORK_MODE_OFF,
    APP_WORK_MODE_OFF,
    0U
};

static bool s_app_work_req_enter_learn = false;
static bool s_app_work_req_exit_learn = false;
#if FEATURE_LIGHT_SENSOR_ADC
static bool s_app_work_adc_power_on = false;
#endif

#ifndef APP_WORK_PWR_ON_THRESHOLD_MV
#define APP_WORK_PWR_ON_THRESHOLD_MV      (2000U)
#endif
#ifndef APP_WORK_PWR_OFF_THRESHOLD_MV
#define APP_WORK_PWR_OFF_THRESHOLD_MV     (1200U)
#endif
#ifndef APP_WORK_PWR_ADC_ACTIVE_LOW
#define APP_WORK_PWR_ADC_ACTIVE_LOW       (0U)
#endif

static App_Work_Mode_t App_Work_SelectStandbyMode(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    if (App_NFC_GetWhitelistCount() == 0U) {
        return APP_WORK_MODE_LEARN_CARD;
    }
#endif
    return APP_WORK_MODE_OFF;
}

static void App_Work_ApplyModeEntry(App_Work_Mode_t mode)
{
    g_app_work_status.prev_mode = g_app_work_status.mode;
    g_app_work_status.mode = mode;
    g_app_work_status.mode_enter_ms = sys_tick_1ms;

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    if (mode == APP_WORK_MODE_LEARN_CARD) {
        App_NFC_EnterLearnMode();
    } else {
        App_NFC_ExitLearnMode();
    }
#endif

    if ((mode == APP_WORK_MODE_WORK) && (g_app_work_status.prev_mode != APP_WORK_MODE_WORK)) {
        App_UI_EnterSelfTest();
    }
}

static bool App_Work_IsAdcPowerOn(void)
{
#if FEATURE_LIGHT_SENSOR_ADC
    uint32_t v_adc_mv = bsp_adc_get_filtered_voltage();

#if APP_WORK_PWR_ADC_ACTIVE_LOW
    if (!s_app_work_adc_power_on) {
        if (v_adc_mv <= APP_WORK_PWR_ON_THRESHOLD_MV) {
            s_app_work_adc_power_on = true;
        }
    } else {
        if (v_adc_mv >= APP_WORK_PWR_OFF_THRESHOLD_MV) {
            s_app_work_adc_power_on = false;
        }
    }
#else
    if (!s_app_work_adc_power_on) {
        if (v_adc_mv >= APP_WORK_PWR_ON_THRESHOLD_MV) {
            s_app_work_adc_power_on = true;
        }
    } else {
        if (v_adc_mv <= APP_WORK_PWR_OFF_THRESHOLD_MV) {
            s_app_work_adc_power_on = false;
        }
    }
#endif

    return s_app_work_adc_power_on;
#else
    return false;
#endif
}

void App_Work_Init(void)
{
    g_app_work_status.prev_mode = APP_WORK_MODE_OFF;
    g_app_work_status.mode_enter_ms = sys_tick_1ms;
#if FEATURE_LIGHT_SENSOR_ADC
    s_app_work_adc_power_on = false;
#endif
    App_Work_ApplyModeEntry(App_Work_SelectStandbyMode());
}

void App_Work_Task(void)
{
    App_Work_Mode_t next_mode = g_app_work_status.mode;
    bool has_error = (g_dash_error_state != DASH_ERR_NONE);
    bool adc_power_on = App_Work_IsAdcPowerOn();

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    bool is_matched = App_NFC_IsCardMatched();
    bool learn_done = (!g_app_nfc_biz_status.learn_mode) && (App_NFC_GetWhitelistCount() > 0U);
    bool card_swipe_cmd = g_app_nfc_biz_status.match_cmd_active;
#else
    bool is_matched = false;
    bool learn_done = false;
    bool card_swipe_cmd = false;
#endif

    switch (g_app_work_status.mode) {
        case APP_WORK_MODE_OFF:
            if (s_app_work_req_enter_learn) {
                next_mode = APP_WORK_MODE_LEARN_CARD;
            } else if (card_swipe_cmd || adc_power_on || is_matched) {
                next_mode = APP_WORK_MODE_WORK;
            } else {
                next_mode = App_Work_SelectStandbyMode();
            }
            break;

        case APP_WORK_MODE_LEARN_CARD:
            if (s_app_work_req_exit_learn) {
                next_mode = APP_WORK_MODE_OFF;
            } else if (learn_done) {
                next_mode = APP_WORK_MODE_WORK;
            }
            break;

        case APP_WORK_MODE_WORK:
            if (has_error) {
                next_mode = APP_WORK_MODE_ERROR;
            } else if (s_app_work_req_enter_learn) {
                next_mode = APP_WORK_MODE_LEARN_CARD;
            } else if ((!adc_power_on) || card_swipe_cmd) {
                next_mode = APP_WORK_MODE_OFF;
            }
            break;

        case APP_WORK_MODE_ERROR:
        default:
            if ((!adc_power_on) || card_swipe_cmd) {
                next_mode = APP_WORK_MODE_OFF;
            }
            break;
    }

    s_app_work_req_enter_learn = false;
    s_app_work_req_exit_learn = false;

    if (next_mode != g_app_work_status.mode) {
        App_Work_ApplyModeEntry(next_mode);
    }
}

App_Work_Mode_t App_Work_GetMode(void)
{
    return g_app_work_status.mode;
}

bool App_Work_IsMode(App_Work_Mode_t mode)
{
    return (g_app_work_status.mode == mode);
}

void App_Work_RequestEnterLearnMode(void)
{
    s_app_work_req_enter_learn = true;
    s_app_work_req_exit_learn = false;
}

void App_Work_RequestExitLearnMode(void)
{
    s_app_work_req_exit_learn = true;
    s_app_work_req_enter_learn = false;
}
