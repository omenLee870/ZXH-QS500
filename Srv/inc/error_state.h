#ifndef __ERROR_STATE_H
#define __ERROR_STATE_H

#include <stdint.h>

/**
 * @file error_state.h
 * @brief 仪表应用层全局故障状态定义。
 *
 * 当前故障状态由协议/业务任务写入，UI 任务读取后决定是否显示故障码。
 */

typedef enum {
    DASH_ERR_NONE = 0,            /* 无故障，UI 正常显示业务数据。 */
    DASH_ERR_E1_YXT_OFFLINE = 1,  /* YXT 通信超时/离线，UI 显示 E1。 */
} DashErrorState_t;

/**
 * @brief 当前仪表故障状态。
 *
 * 使用 volatile 是因为该状态可能被不同任务在主循环轮询过程中读写。
 */
extern volatile DashErrorState_t g_dash_error_state;

#endif
