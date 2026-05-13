/**
 * @file scheduler.c
 * @brief 应用层协作式任务调度器。
 *
 * 本调度器基于 TIM1 维护的 sys_tick_1ms 毫秒节拍运行。
 * 它只负责按周期调用任务函数，不提供抢占、优先级或阻塞等待机制；
 * 因此每个 task 都应保持短小，避免长延时影响显示扫描和协议解码。
 */
#include "scheduler.h"
#include "sys_config.h"
#include "app_work.h"
#include "app_odo.h"
#if FEATURE_QS500_NY8_LAMP
#include "drv_ny8_lamp.h"
#endif
#if FEATURE_QS500_NFC_WS1850
#include "drv_ws1850.h"
#include "app_nfc.h"
#endif
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
#include "bsp_adc.h"
#endif
#include <stddef.h>

/* 外部引入系统毫秒计数，由 Bsp 定时器中断按 1ms 递增。 */
extern volatile uint32_t sys_tick_1ms;

/* ------------------------------------------------------------------
 * [任务注册区]
 * 任务表是整个应用层的节拍入口，新增周期业务时在这里注册：
 * - task_func：具体任务函数。
 * - interval_ms：任务运行周期。
 * - last_run_time：调度器内部维护的上次运行时间。
 * ------------------------------------------------------------------ */
 
/* 显示扫描任务由 app_ui.c 实现，调度器只持有函数声明。 */
extern void Task_DisplayUpdate(void);
#if FEATURE_YXT_COMM
/* YXT 协议位流解码任务，只有目标配置启用通信时才参与调度。 */
extern void YXT_Decode_Task(void);
#endif

/* UI 业务映射任务：把速度、SOC、灯状态等业务数据转换为显示缓存。 */
extern void App_UI_Logic_Task(void);
#if (FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
/* 光敏 ADC 自动大灯控制任务，仅在对应功能同时开启时编译。 */
extern void App_Headlight_Control_Task(void);
#endif


static Task_t task_list[] = {
    /* 任务函数                    频率(ms)  上次运行时间 */
    {Task_DisplayUpdate,   4,        0},  /* 物理扫描：4ms 切一组灯，保证动态扫描不闪烁。 */
#if FEATURE_YXT_COMM
    {YXT_Decode_Task,      15,       0},  /* 协议解码：15ms 解析一次收到的 YXT 位流。 */
#endif
#if FEATURE_QS500_NY8_LAMP
    {Drv_NY8_Lamp_Decode_Task, 10,   0},  /* NY8 灯状态解码：把 100us 采样结果转换为稳定灯状态。 */
#endif
#if FEATURE_QS500_NFC_WS1850
    {Drv_WS1850_Task,       20,       0},  /* WS1850 轮询/在线状态维护，产出当前卡片信息。 */
    {App_NFC_Task,          20,       0},  /* NFC 白名单、学卡和匹配业务，消费驱动层卡片信息。 */
#endif
#if defined(PROJECT_TARGET_QS500)
    {App_Work_Task,         20,       0},  /* App 业务总状态机（仅QS500），处理上电、解锁、锁车等流程。 */
#endif
#if FEATURE_QS500_ODO
    {App_ODO_Task,         100,       0},  /* 里程累计：100ms 速度积分一次，并按策略触发掉电保存。 */
#endif
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC && (FEATURE_QS500_BATT_FROM_ADC || QS500_VOLTAGE_DIGIT_TEST_ENABLE)
    {bsp_adc_battery_update_100ms, 100, 0}, /* ADC 电池电压处理：100ms 更新一次 SOC/电池状态/电压调试值。 */
#endif
    {App_UI_Logic_Task,    50,       0},  /* 业务映射：50ms 把速度/挡位/状态计算成显存位图。 */
#if (FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
    {App_Headlight_Control_Task, 20, 0},  /* 大灯控制：根据光敏 ADC 和目标配置控制输出。 */
#endif
};

#define TASK_COUNT (sizeof(task_list) / sizeof(task_list[0]))

/**
 * @brief 调度器初始化。
 *
 * 初始化时先启动随调度器运行的业务模块，再把所有任务的 last_run_time
 * 对齐到当前时间，避免系统刚启动时所有任务因为默认 0 时间戳立即集中执行。
 */
void Scheduler_Init(void) {
    uint32_t current_time = sys_tick_1ms;
#if FEATURE_QS500_NFC_WS1850
    /* NFC 相关模块存在依赖顺序：先初始化芯片驱动，再初始化 NFC 业务和 App 状态机。 */
    Drv_WS1850_Init();
    App_NFC_Init();
#endif
#if defined(PROJECT_TARGET_QS500)
    /* App 状态机仅在 QS500 目标初始化；TLGX 量产链路不进入该状态机。 */
    App_Work_Init();
#endif
#if FEATURE_QS500_ODO
    /* 里程模块依赖 YXT 速度输入和 Flash 参数区，启动时先读取历史值。 */
    App_ODO_Init();
#endif
    for (int i = 0; i < TASK_COUNT; i++) {
        task_list[i].last_run_time = current_time;
    }
}

/**
 * @brief 调度器核心执行器，放在 main 的 while(1) 中。
 *
 * 每轮遍历任务表，用当前毫秒计数减去上次运行时间判断周期是否到达。
 * 使用无符号减法可以自然兼容 sys_tick_1ms 回绕，只要任务周期远小于 32bit 回绕时间。
 */
void Scheduler_Run(void) {
    uint32_t current_time = sys_tick_1ms;

    for (int i = 0; i < TASK_COUNT; i++) {
        /* 判断时间片是否到达；到达后先更新时间戳，再执行任务。 */
        if (current_time - task_list[i].last_run_time >= task_list[i].interval_ms) {
            task_list[i].last_run_time = current_time;
            
            if (task_list[i].task_func != NULL) {
                task_list[i].task_func(); /* 执行任务，任务内部不能长时间阻塞。 */
            }
        }
    }
}
