/**
 * @file app_work.h
 * @brief 应用工作模式状态机接口。
 */
#ifndef __APP_WORK_H
#define __APP_WORK_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief 应用工作模式枚举。
 */
typedef enum {
    APP_WORK_MODE_OFF = 0,         /* 关机/待机模式 */
    APP_WORK_MODE_LEARN_CARD = 1,  /* NFC 学习卡模式 */
    APP_WORK_MODE_WORK = 2,        /* 正常工作模式 */
    APP_WORK_MODE_ERROR = 3        /* 错误保护模式 */
} App_Work_Mode_t;

/**
 * @brief 应用工作状态记录。
 */
typedef struct {
    App_Work_Mode_t mode;          /* 当前工作模式 */
    App_Work_Mode_t prev_mode;     /* 上一次工作模式，用于判断模式入口动作 */
    uint32_t mode_enter_ms;        /* 进入当前模式时的系统时间，单位 ms */
} App_Work_Status_t;

/**
 * @brief 应用工作状态全局对象。
 */
extern App_Work_Status_t g_app_work_status;

/**
 * @brief 初始化应用工作状态机。
 */
void App_Work_Init(void);

/**
 * @brief 应用工作状态机周期任务。
 *
 * 该任务由调度器周期调用，统一消费学卡请求、NFC 匹配事件、ADC 电门状态和错误状态，
 * 并在 OFF/LEARN_CARD/WORK/ERROR 四个模式之间切换。
 */
void App_Work_Task(void);

/**
 * @brief 获取当前应用工作模式。
 * @retval App_Work_Mode_t 当前模式。
 */
App_Work_Mode_t App_Work_GetMode(void);

/**
 * @brief 判断当前是否处于指定工作模式。
 * @param mode 待判断的模式。
 * @retval true 当前处于指定模式。
 * @retval false 当前不处于指定模式。
 */
bool App_Work_IsMode(App_Work_Mode_t mode);

/**
 * @brief 查询 OFF 模式下 NFC 未匹配短提示是否处于激活窗口。
 * @retval true  提示窗口激活中，UI 可显示 NFC 未匹配闪烁提示。
 * @retval false 提示窗口未激活。
 * @note 该接口仅用于显示层提示，不参与模式切换判定。
 */
bool App_Work_IsOffUnmatchHintActive(void);

/**
 * @brief 请求进入 NFC 学习卡模式。
 */
void App_Work_RequestEnterLearnMode(void);

/**
 * @brief 请求退出 NFC 学习卡模式。
 */
void App_Work_RequestExitLearnMode(void);

#endif
