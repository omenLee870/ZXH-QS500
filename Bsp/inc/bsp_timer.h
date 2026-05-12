/**
 * @file bsp_timer.h
 * @brief BSP 定时器接口。
 */
#ifndef __BSP_TIMER_H
#define __BSP_TIMER_H

#include "ciu32f003_std.h"

/**
 * @brief 系统定时器初始化 (配置为100us周期)
 * @note 初始化后 TIM1 中断会周期性维护 sys_tick_1ms，并为一线通/NY8 等采样模块提供时间基准。
 */
void BSP_Timer_Init(void);

#endif
