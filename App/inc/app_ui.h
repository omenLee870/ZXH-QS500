/**
 * @file app_ui.h
 * @brief 应用层显示与灯光控制接口。
 */
#ifndef __APP_UI_H
#define __APP_UI_H

#include <stdint.h>

/* 显示扫描组数量：DA、DB、DC 三组分时刷新。 */
#define NUM_SCAN_GROUPS    3

/**
 * @brief 初始化显示业务
 */
void App_UI_Init(void);

/**
 * @brief 进入开机显示动画，可供上电或其它入口触发
 */
void App_UI_EnterBootDisplay(void);

/**
 * @brief 进入显示自检流程。
 */
void App_UI_EnterSelfTest(void);

/**
 * @brief UI 逻辑刷新任务 (由调度器以较低频率调用，如 50ms)
 *
 * 负责把协议解析、电池电量、NFC 状态、灯光状态、错误状态等业务数据转换为显示缓存。
 * 该任务不直接切换扫描组，也不直接保证某一位灯立刻点亮；真实物理输出由 Task_DisplayUpdate() 完成。
 */
void App_UI_Logic_Task(void);

/**
 * @brief 硬件扫描任务 (由调度器以高频率调用，如 4ms)
 *
 * 负责把 App_UI_Logic_Task() 已生成的缓存分时写入 SM16306，并完成 DA/DB/DC 组选通。
 * 该任务需要保持短小稳定，避免扫描周期抖动导致显示闪烁。
 */
void Task_DisplayUpdate(void);

/**
 * @brief 自动大灯控制任务
 *
 * 启用自动大灯时根据 ADC 光照电压控制大灯输出；QS500 关闭自动大灯时，
 * 大灯状态改由 NY8 灯测数据进入 UI 显示链路。
 */
void App_Headlight_Control_Task(void);

#endif
