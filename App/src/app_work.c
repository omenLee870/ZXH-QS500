#include "app_work.h"

#include "sys_config.h"
#include "app_nfc.h"
#include "app_ui.h"
#include "error_state.h"

extern volatile uint32_t sys_tick_1ms;

App_Work_Status_t g_app_work_status = {
    APP_WORK_MODE_OFF,
    APP_WORK_MODE_OFF,
    0U
};

static bool s_app_work_req_enter_learn = false;
static bool s_app_work_req_exit_learn = false;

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
        App_UI_EnterBootDisplay();
    }
}

void App_Work_Init(void)
{
    g_app_work_status.prev_mode = APP_WORK_MODE_OFF;
    g_app_work_status.mode_enter_ms = sys_tick_1ms;
    App_Work_ApplyModeEntry(App_Work_SelectStandbyMode());
}

void App_Work_Task(void)
{
    App_Work_Mode_t next_mode = g_app_work_status.mode;
    bool has_error = (g_dash_error_state != DASH_ERR_NONE);

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    bool is_matched = App_NFC_IsCardMatched();
    bool learn_done = (!g_app_nfc_biz_status.learn_mode) && (App_NFC_GetWhitelistCount() > 0U);
#else
    bool is_matched = false;
    bool learn_done = false;
#endif

    if (has_error) {
        next_mode = APP_WORK_MODE_ERROR;
    } else {
        switch (g_app_work_status.mode) {
            case APP_WORK_MODE_OFF:
                if (s_app_work_req_enter_learn) {
                    next_mode = APP_WORK_MODE_LEARN_CARD;
                } else if (is_matched) {
                    next_mode = APP_WORK_MODE_WORK;
                } else {
                    next_mode = App_Work_SelectStandbyMode();
                }
                break;

            case APP_WORK_MODE_LEARN_CARD:
                if (s_app_work_req_exit_learn) {
                    next_mode = APP_WORK_MODE_OFF;
                } else if (learn_done) {
                    next_mode = is_matched ? APP_WORK_MODE_WORK : APP_WORK_MODE_OFF;
                }
                break;

            case APP_WORK_MODE_WORK:
                if (s_app_work_req_enter_learn) {
                    next_mode = APP_WORK_MODE_LEARN_CARD;
                } else if (!is_matched) {
                    next_mode = App_Work_SelectStandbyMode();
                }
                break;

            case APP_WORK_MODE_ERROR:
            default:
                if (!has_error) {
                    if (is_matched) {
                        next_mode = APP_WORK_MODE_WORK;
                    } else {
                        next_mode = App_Work_SelectStandbyMode();
                    }
                }
                break;
        }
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
