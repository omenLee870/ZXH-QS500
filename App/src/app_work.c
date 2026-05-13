/**
 * @file app_work.c
 * @brief 应用工作模式状态机。
 * @note 负责根据 NFC 事件、电源检测和错误状态在关机、学习卡、工作、错误模式之间切换。
 */
#include "app_work.h"

#include "sys_config.h"
#include "app_nfc.h"
#include "app_ui.h"
#include "app_odo.h"
#include "error_state.h"
#if FEATURE_LIGHT_SENSOR_ADC
#include "bsp_adc.h"
#endif

/* 系统 1ms Tick，由 BSP 定时器中断维护，用于记录模式进入时间。 */
extern volatile uint32_t sys_tick_1ms;

/* 应用工作状态全局对象，供 UI、业务逻辑或调试代码读取当前模式。 */
App_Work_Status_t g_app_work_status = {
    APP_WORK_MODE_OFF,
    APP_WORK_MODE_OFF,
    0U
};

/* 外部请求标志：由接口函数置位，在 App_Work_Task() 中统一消费并清零。 */
static bool s_app_work_req_enter_learn = false;
static bool s_app_work_req_exit_learn = false;
#if FEATURE_LIGHT_SENSOR_ADC
/* ADC 电源检测的滞回状态，避免输入电压在阈值附近抖动导致模式频繁切换。 */
static bool s_app_work_adc_power_on = false;
/* ADC 上电确认计数：连续满足上电阈值才判定上电。 */
static uint8_t s_app_work_adc_on_confirm_cnt = 0U;
/* ADC 下电确认计数：连续满足下电阈值才判定下电。 */
static uint8_t s_app_work_adc_off_confirm_cnt = 0U;
#endif
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
/* 刷卡上下电防连触锁：锁定期间忽略新的 MATCH 事件。 */
static bool s_app_work_card_toggle_lock = false;
/* 刷卡防连触锁超时时间戳（ms）。 */
static uint32_t s_app_work_card_toggle_lock_until_ms = 0U;
#endif
/* OFF 模式下 UNMATCH 提示有效截止时间戳（ms）。 */
static uint32_t s_app_work_off_unmatch_hint_until_ms = 0U;

#ifndef APP_WORK_PWR_ON_THRESHOLD_MV
/* 电源判定为开启的默认阈值，单位 mV，可由目标板配置覆盖。 */
#define APP_WORK_PWR_ON_THRESHOLD_MV      (2000U)
#endif
#ifndef APP_WORK_PWR_OFF_THRESHOLD_MV
/* 电源判定为关闭的默认阈值，单位 mV，与开启阈值形成滞回区间。 */
#define APP_WORK_PWR_OFF_THRESHOLD_MV     (1200U)
#endif
#ifndef APP_WORK_PWR_ADC_ACTIVE_LOW
/* ADC 电源检测极性：0 表示电压高为上电，1 表示电压低为上电。 */
#define APP_WORK_PWR_ADC_ACTIVE_LOW       (0U)
#endif
#ifndef APP_WORK_PWR_ON_CONFIRM_COUNT
/* ADC 上电连续确认次数，降低瞬态抖动误判。 */
#define APP_WORK_PWR_ON_CONFIRM_COUNT     (3U)
#endif
#ifndef APP_WORK_PWR_OFF_CONFIRM_COUNT
/* ADC 下电连续确认次数，降低瞬态抖动误判。 */
#define APP_WORK_PWR_OFF_CONFIRM_COUNT    (3U)
#endif
#ifndef APP_WORK_CARD_TOGGLE_LOCK_MS
/* 刷卡上下电防连触锁窗口（ms）。 */
#define APP_WORK_CARD_TOGGLE_LOCK_MS      (800U)
#endif
#ifndef APP_WORK_OFF_UNMATCH_HINT_MS
/* OFF 模式下刷卡失败提示持续时长（ms）。 */
#define APP_WORK_OFF_UNMATCH_HINT_MS      (500U)
#endif
#ifndef APP_WORK_RUN_EXIT_HOLD_MS
/* RUN 模式最小保持时长（ms）：
 * 进入 RUN 后至少保持该时长，才允许 ADC/刷卡触发下电，避免上电瞬态或误触导致“刚亮就灭”。
 */
#define APP_WORK_RUN_EXIT_HOLD_MS         (1200U)
#endif

/**
 * @brief 安全时间比较函数（支持 tick 溢出场景）。
 */
static bool App_Work_TimeExpired(uint32_t now_ms, uint32_t deadline_ms)
{
    return ((int32_t)(now_ms - deadline_ms) >= 0);
}

/**
 * @brief 判定本次 MATCH 事件是否允许触发上下电动作。
 * @param is_matched 当前是否仍检测到匹配卡（持续态）。
 * @param now_ms 当前时间戳（ms）。
 * @retval true  可接收该 MATCH 事件并触发上下电动作。
 * @retval false 处于锁定窗口，忽略该 MATCH 事件。
 * @note 释放条件：
 *       1) 锁定超时；
 *       2) 卡片离开感应区（不再 matched）。
 */
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
static bool App_Work_CanAcceptMatchEvent(bool is_matched, uint32_t now_ms)
{
    if (!s_app_work_card_toggle_lock) {
        return true;
    }

    if ((!is_matched) || App_Work_TimeExpired(now_ms, s_app_work_card_toggle_lock_until_ms)) {
        s_app_work_card_toggle_lock = false;
        return true;
    }

    return false;
}
#endif

/**
 * @brief 判定 RUN 模式是否已满足“允许下电”的最小保持时间。
 * @param now_ms 当前时间戳（ms）。
 * @retval true  已满足最小保持，可响应 RUN->OFF 下电触发。
 * @retval false 仍处于保持窗口，暂不允许下电触发。
 * @note 使用无符号差值比较，天然支持系统 tick 回绕。
 */
static bool App_Work_IsRunExitHoldElapsed(uint32_t now_ms)
{
    uint32_t elapsed_ms;

    if (g_app_work_status.mode != APP_WORK_MODE_WORK) {
        return true;
    }

    elapsed_ms = now_ms - g_app_work_status.mode_enter_ms;
    return (elapsed_ms >= APP_WORK_RUN_EXIT_HOLD_MS);
}

/**
 * @brief 选择待机时的默认工作模式。
 * @retval App_Work_Mode_t 如果 QS500 NFC 未学习卡片则进入学习模式，否则保持关机模式。
 */
static App_Work_Mode_t App_Work_SelectStandbyMode(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    if (App_NFC_GetWhitelistCount() == 0U) {
        return APP_WORK_MODE_LEARN_CARD;
    }
#endif
    return APP_WORK_MODE_OFF;
}

/**
 * @brief 执行工作模式切换时的统一入口动作。
 * @param mode 目标工作模式。
 * @note 该函数会记录前一模式、刷新进入时间，并同步 NFC 学习状态和 UI 自检入口。
 */
static void App_Work_ApplyModeEntry(App_Work_Mode_t mode)
{
    g_app_work_status.prev_mode = g_app_work_status.mode;
    g_app_work_status.mode = mode;
    g_app_work_status.mode_enter_ms = sys_tick_1ms;

#if FEATURE_QS500_ODO
    /* 进入 OFF 时触发一次立即保存，确保上电运行后新增里程及时落盘。 */
    if ((mode == APP_WORK_MODE_OFF) && (g_app_work_status.prev_mode != APP_WORK_MODE_OFF)) {
        App_ODO_RequestSaveNow();
    }
#endif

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

/**
 * @brief 根据 ADC 电压判断外部电源是否处于开启状态。
 * @retval true 电源处于开启状态。
 * @retval false 电源处于关闭状态或当前工程未启用光感/电压 ADC 检测。
 * @note 使用开启/关闭两个阈值实现滞回，减少边界电压抖动造成的状态翻转。
 */
static bool App_Work_IsAdcPowerOn(void)
{
#if FEATURE_LIGHT_SENSOR_ADC
    /* 读取滤波后的 ADC 电压输入，作为电门上/下电判定基础。 */
    uint32_t v_adc_mv = bsp_adc_get_filtered_voltage();
    bool on_cond;
    bool off_cond;

#if APP_WORK_PWR_ADC_ACTIVE_LOW
    /* ActiveLow：低电平（低电压）判上电，高电平（高电压）判下电。 */
    on_cond = (v_adc_mv <= APP_WORK_PWR_ON_THRESHOLD_MV);
    off_cond = (v_adc_mv >= APP_WORK_PWR_OFF_THRESHOLD_MV);
#else
    /* ActiveHigh：高电平（高电压）判上电，低电平（低电压）判下电。 */
    on_cond = (v_adc_mv >= APP_WORK_PWR_ON_THRESHOLD_MV);
    off_cond = (v_adc_mv <= APP_WORK_PWR_OFF_THRESHOLD_MV);
#endif

    if (!s_app_work_adc_power_on) {
        /* 当前判定为下电：只有连续达到上电条件 N 次，才切到上电。 */
        if (on_cond) {
            if (s_app_work_adc_on_confirm_cnt < 0xFFU) {
                s_app_work_adc_on_confirm_cnt++;
            }
            if (s_app_work_adc_on_confirm_cnt >= APP_WORK_PWR_ON_CONFIRM_COUNT) {
                s_app_work_adc_power_on = true;
                s_app_work_adc_on_confirm_cnt = 0U;
            }
        } else {
            s_app_work_adc_on_confirm_cnt = 0U;
        }
        /* 下电态不累计下电确认计数。 */
        s_app_work_adc_off_confirm_cnt = 0U;
    } else {
        /* 当前判定为上电：只有连续达到下电条件 N 次，才切到下电。 */
        if (off_cond) {
            if (s_app_work_adc_off_confirm_cnt < 0xFFU) {
                s_app_work_adc_off_confirm_cnt++;
            }
            if (s_app_work_adc_off_confirm_cnt >= APP_WORK_PWR_OFF_CONFIRM_COUNT) {
                s_app_work_adc_power_on = false;
                s_app_work_adc_off_confirm_cnt = 0U;
            }
        } else {
            s_app_work_adc_off_confirm_cnt = 0U;
        }
        s_app_work_adc_on_confirm_cnt = 0U;
    }

    return s_app_work_adc_power_on;
#else
    return false;
#endif
}

/**
 * @brief 初始化应用工作状态机。
 * @note 初始化后根据项目目标和 NFC 白名单状态选择默认待机模式。
 */
void App_Work_Init(void)
{
    g_app_work_status.prev_mode = APP_WORK_MODE_OFF;
    g_app_work_status.mode_enter_ms = sys_tick_1ms;
#if FEATURE_LIGHT_SENSOR_ADC
    s_app_work_adc_power_on = false;
    s_app_work_adc_on_confirm_cnt = 0U;
    s_app_work_adc_off_confirm_cnt = 0U;
#endif
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    s_app_work_card_toggle_lock = false;
    s_app_work_card_toggle_lock_until_ms = 0U;
#endif
    s_app_work_off_unmatch_hint_until_ms = 0U;
    App_Work_ApplyModeEntry(App_Work_SelectStandbyMode());
}

/**
 * @brief 应用工作状态机周期任务。
 * @note 由调度器周期调用，统一处理模式请求、NFC 事件、电源状态和错误状态。
 *
 * 本任务是 QS500 应用层的总状态机，输入来源包括：
 * - 外部接口置位的进入/退出学卡请求；
 * - App_NFC_Task() 产生的匹配/不匹配事件；
 * - ADC 电门电压换算出的上电/断电状态；
 * - g_dash_error_state 表示的一线通离线等系统错误。
 *
 * 状态切换规则：
 * - OFF：等待学卡请求、NFC 匹配事件或电门上电；
 * - LEARN_CARD：等待学卡成功或退出学卡请求；
 * - WORK：正常工作时遇到错误进入 ERROR，刷匹配卡或电门断电则回 OFF；
 * - ERROR：保持错误显示，直到电门断电或刷匹配卡回 OFF。
 *
 * 所有模式入口副作用统一放在 App_Work_ApplyModeEntry()，因此这里先计算 next_mode，
 * 再在最后集中切换，避免同一轮任务中多次进入模式。
 */
void App_Work_Task(void)
{
    uint32_t now_ms = sys_tick_1ms;
    App_Work_Mode_t next_mode = g_app_work_status.mode;
    bool has_error = (g_dash_error_state != DASH_ERR_NONE);
    bool adc_power_on = App_Work_IsAdcPowerOn();
    /* RUN 最小保持窗口判定：用于限制 RUN 态的下电触发时机。 */
    bool run_exit_hold_elapsed = App_Work_IsRunExitHoldElapsed(now_ms);

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    bool learn_done = (!g_app_nfc_biz_status.learn_mode) && (App_NFC_GetWhitelistCount() > 0U);
    bool is_matched = App_NFC_IsCardMatched();
    App_NFC_Event_t nfc_event = App_NFC_PopEvent();
    bool card_match_event = false;

    /* UNMATCH 事件：用于 OFF 态短提示，不触发模式切换。 */
    if (nfc_event == APP_NFC_EVENT_UNMATCH) {
        /* 刷卡失败后允许下一次 MATCH 直接生效，故释放连触锁。 */
        s_app_work_card_toggle_lock = false;
        if (g_app_work_status.mode == APP_WORK_MODE_OFF) {
            s_app_work_off_unmatch_hint_until_ms = now_ms + APP_WORK_OFF_UNMATCH_HINT_MS;
        }
    } else if (nfc_event == APP_NFC_EVENT_MATCH) {
        /* MATCH 事件：通过防连触锁判定后，才作为上下电触发边沿。 */
        if (App_Work_CanAcceptMatchEvent(is_matched, now_ms)) {
            card_match_event = true;
            s_app_work_card_toggle_lock = true;
            s_app_work_card_toggle_lock_until_ms = now_ms + APP_WORK_CARD_TOGGLE_LOCK_MS;
        }
    }
#else
    bool learn_done = false;
    bool card_match_event = false;
#endif

    /* 根据当前模式和输入事件计算下一模式，实际切换在 switch 之后统一执行。 */
    switch (g_app_work_status.mode) {
        case APP_WORK_MODE_OFF:
            if (s_app_work_req_enter_learn) {
                next_mode = APP_WORK_MODE_LEARN_CARD;
            } else if (card_match_event || adc_power_on) {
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
            } else if (run_exit_hold_elapsed && ((!adc_power_on) || card_match_event)) {
                /* RUN 下电白名单触发：
                 * 1) ADC 判定下电；
                 * 2) 匹配卡再次刷卡触发下电；
                 * 且必须满足 RUN 最小保持时间，抑制刚上电阶段抖动。
                 */
                next_mode = APP_WORK_MODE_OFF;
            }
            break;

        case APP_WORK_MODE_ERROR:
        default:
            /* ERROR 模式动作白名单：
             * 仅允许 ADC 下电或匹配卡下电，忽略其它请求/输入，保证故障态行为稳定可预测。
             */
            if ((!adc_power_on) || card_match_event) {
                next_mode = APP_WORK_MODE_OFF;
            }
            break;
    }

    /* 单次请求只在本轮任务中生效，防止旧请求反复触发状态切换。 */
    s_app_work_req_enter_learn = false;
    s_app_work_req_exit_learn = false;

    if (next_mode != g_app_work_status.mode) {
        App_Work_ApplyModeEntry(next_mode);
    }
}

/**
 * @brief 获取当前应用工作模式。
 * @retval App_Work_Mode_t 当前模式。
 */
App_Work_Mode_t App_Work_GetMode(void)
{
    return g_app_work_status.mode;
}

/**
 * @brief 判断当前是否处于指定工作模式。
 * @param mode 待比较的工作模式。
 * @retval true 当前处于指定模式。
 * @retval false 当前不处于指定模式。
 */
bool App_Work_IsMode(App_Work_Mode_t mode)
{
    return (g_app_work_status.mode == mode);
}

/**
 * @brief 请求进入 NFC 学习卡模式。
 * @note 请求会在下一次 App_Work_Task() 中被消费。
 */
void App_Work_RequestEnterLearnMode(void)
{
    s_app_work_req_enter_learn = true;
    s_app_work_req_exit_learn = false;
}

/**
 * @brief 请求退出 NFC 学习卡模式。
 * @note 请求会在下一次 App_Work_Task() 中被消费。
 */
void App_Work_RequestExitLearnMode(void)
{
    s_app_work_req_exit_learn = true;
    s_app_work_req_enter_learn = false;
}

bool App_Work_IsOffUnmatchHintActive(void)
{
    /* 该提示只在 OFF 模式显示，其他模式统一返回 false。 */
    if (g_app_work_status.mode != APP_WORK_MODE_OFF) {
        return false;
    }
    /* 当前时间未超过提示截止时刻，则保持提示激活。 */
    return (!App_Work_TimeExpired(sys_tick_1ms, s_app_work_off_unmatch_hint_until_ms));
}
