#ifndef __SCHEDULER_H
#define __SCHEDULER_H

#include <stdint.h>

/**
 * @file scheduler.h
 * @brief 简单协作式任务调度器接口。
 *
 * 调度器不做抢占、不切换栈，也不保存任务上下文；
 * 每个任务函数都在 main while(1) 中被轮询调用，因此任务内部应尽快返回。
 */

/**
 * @brief 单个周期任务的调度参数。
 */
typedef struct {
    void (*task_func)(void);  /* 任务函数指针，任务原型固定为 void task(void)。 */
    uint32_t interval_ms;     /* 任务期望运行间隔，单位 ms。 */
    uint32_t last_run_time;   /* 上次运行的 sys_tick_1ms 时间戳。 */
} Task_t;

/**
 * @brief 初始化调度器和需要随调度器启动的业务模块。
 */
void Scheduler_Init(void);

/**
 * @brief 调度器轮询入口，放在 main 的 while(1) 中持续调用。
 */
void Scheduler_Run(void);

#endif
