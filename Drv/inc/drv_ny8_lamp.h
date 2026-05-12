/**
 * @file drv_ny8_lamp.h
 * @brief QS500 NY8A051H 灯测状态接口。
 */
#ifndef __DRV_NY8_LAMP_H
#define __DRV_NY8_LAMP_H

#include <stdbool.h>
#include <stdint.h>

/* QS500 灯测IC（NY8A051H）经 DAT 上报的灯状态 */
typedef struct {
    bool left_turn;     /* 左转 */
    bool right_turn;    /* 右转 */
    bool marker_light;  /* 示廓灯 */
    bool fog_light;     /* 雾灯 */
    bool headlight;     /* 大灯 */
    bool valid;         /* 最近是否收到有效帧 */
} NY8Lamp_Data_t;

/**
 * @brief NY8 灯光状态全局输出。
 */
extern NY8Lamp_Data_t g_ny8_lamp_data;

/**
 * @brief NY8 DAT 100us 采样处理函数。
 *
 * 该函数由 TIM1 中断调用，只统计 DAT 高低电平宽度和接收 bit，
 * 不在中断里更新最终业务灯状态。
 */
void Drv_NY8_Lamp_Sampling_Handler(void);

/**
 * @brief NY8 灯光状态解码任务。
 *
 * 该任务由调度器周期调用，消费采样阶段得到的完整帧，
 * 做连续帧稳定判断后更新 g_ny8_lamp_data。
 */
void Drv_NY8_Lamp_Decode_Task(void);

#endif
