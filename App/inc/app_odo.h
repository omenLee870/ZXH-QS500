/**
 * @file app_odo.h
 * @brief 里程累计与持久化接口（QS500）。
 */
#ifndef __APP_ODO_H
#define __APP_ODO_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief 里程运行状态（单位说明见各字段注释）。
 */
typedef struct {
    uint32_t total_01km;      /* 总里程，单位 0.1km（deci-km）。 */
    uint32_t trip_01km;       /* 小计里程，单位 0.1km（deci-km）。 */
    uint32_t total_mm_res;    /* 总里程余数，单位 mm，范围 0~99999（不足 0.1km 的部分）。 */
    uint32_t trip_mm_res;     /* 小计里程余数，单位 mm，范围 0~99999（不足 0.1km 的部分）。 */
    bool loaded_from_flash;   /* 是否已从 Flash 成功加载有效里程数据。 */
} App_ODO_Status_t;

/* 里程状态全局对象，供上层显示/业务读取。 */
extern App_ODO_Status_t g_app_odo_status;

/**
 * @brief 初始化里程模块（读取 Flash 历史里程）。
 */
void App_ODO_Init(void);

/**
 * @brief 里程周期任务（建议 100ms 调用）。
 * @note 任务内部会按实际 dt_ms 积分速度并按策略触发保存。
 */
void App_ODO_Task(void);

/**
 * @brief 请求立即保存一次里程到 Flash（通常用于下电入口）。
 */
void App_ODO_RequestSaveNow(void);

/**
 * @brief 清零小计里程并触发保存。
 */
void App_ODO_ClearTrip(void);

/**
 * @brief 清零总里程和小计里程并立即触发保存。
 */
void App_ODO_ClearAll(void);

/**
 * @brief 获取总里程（0.1km）。
 */
uint32_t App_ODO_GetTotal01km(void);

/**
 * @brief 获取小计里程（0.1km）。
 */
uint32_t App_ODO_GetTrip01km(void);

#endif
