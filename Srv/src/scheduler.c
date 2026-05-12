#include "scheduler.h"
#include "sys_config.h"
#include "app_work.h"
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

/* 外部引入系统毫秒计数 */
extern volatile uint32_t sys_tick_1ms;

/* ------------------------------------------------------------------
 * [任务注册区]
 * 以后新增功能（比如转向灯闪烁、电量计算），只需在这里加一行
 * ------------------------------------------------------------------ */
 
// 暂时放空函数作为占位符，后续我们会把具体的业务填进去
extern void Task_DisplayUpdate(void);
#if FEATURE_YXT_COMM
extern void YXT_Decode_Task(void);
#endif

extern void App_UI_Logic_Task(void);
#if (FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
extern void App_Headlight_Control_Task(void);
#endif


static Task_t task_list[] = {
    /* 任务函数            频率(ms)  上次运行时间 */
    {Task_DisplayUpdate,   4,        0},  // 物理扫描：4ms切一组灯，保证不闪烁
#if FEATURE_YXT_COMM
    {YXT_Decode_Task,      15,       0},  // 协议解码：15ms解析一次收到的位
#endif
#if FEATURE_QS500_NY8_LAMP
    {Drv_NY8_Lamp_Decode_Task, 10,   0},  // NY8灯测DAT解码
#endif
#if FEATURE_QS500_NFC_WS1850
    {Drv_WS1850_Task,       20,       0},  // WS1850 轮询/在线状态维护
    {App_NFC_Task,          20,       0},  // NFC 白名单/学卡/匹配业务
    {App_Work_Task,         20,       0},  // App业务总状态机
#endif
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    {bsp_adc_battery_update_100ms, 100, 0}, // ADC电池电压处理：100ms
#endif
    {App_UI_Logic_Task,    50,       0},  // 业务映射：50ms把速度/挡位算成显存位图
#if (FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
    {App_Headlight_Control_Task, 20, 0},  // 大灯控制
#endif
};

#define TASK_COUNT (sizeof(task_list) / sizeof(task_list[0]))

/**
 * @brief 调度器初始化
 */
void Scheduler_Init(void) {
    uint32_t current_time = sys_tick_1ms;
#if FEATURE_QS500_NFC_WS1850
    Drv_WS1850_Init();
    App_NFC_Init();
    App_Work_Init();
#endif
    for (int i = 0; i < TASK_COUNT; i++) {
        task_list[i].last_run_time = current_time;
    }
}

/**
 * @brief 调度器核心执行器 (放在 main 的 while(1) 中)
 */
void Scheduler_Run(void) {
    uint32_t current_time = sys_tick_1ms;

    for (int i = 0; i < TASK_COUNT; i++) {
        // 判断时间片是否到达 (考虑了 sys_tick_1ms 溢出的情况)
        if (current_time - task_list[i].last_run_time >= task_list[i].interval_ms) {
            task_list[i].last_run_time = current_time;
            
            if (task_list[i].task_func != NULL) {
                task_list[i].task_func(); // 执行任务
            }
        }
    }
}
