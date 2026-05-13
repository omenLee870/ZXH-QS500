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

/**
 * @brief 获取最近一次完整接收的 NY8 6bit 原始帧。
 * @retval uint8_t 原始帧值（bit5..bit0，范围 0x00~0x3F）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetLatestFrame(void);

/**
 * @brief 获取 NY8 连续相同帧稳定计数。
 * @retval uint8_t 稳定计数值（0 表示当前未形成稳定帧）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetStableCount(void);

/**
 * @brief 获取 NY8 当前接收状态机状态。
 * @retval uint8_t 0=WAIT_SYNC_LOW,1=WAIT_SYNC_HIGH,2=DATA_BITS。
 */
uint8_t Drv_NY8_Lamp_Debug_GetRxState(void);

/**
 * @brief 获取同步头低电平命中计数（8bit滚动计数）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetSyncLowOkCount(void);

/**
 * @brief 获取同步头高电平命中计数（8bit滚动计数）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetSyncHighOkCount(void);

/**
 * @brief 获取完整帧接收计数（8bit滚动计数）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetFrameOkCount(void);

/**
 * @brief 获取 bit 解码失败计数（8bit滚动计数）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetBitErrCount(void);

/**
 * @brief 获取最近一次参与判定的低电平宽度（100us ticks）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetLastLowTicks(void);

/**
 * @brief 获取最近一次参与判定的高电平宽度（100us ticks）。
 */
uint8_t Drv_NY8_Lamp_Debug_GetLastHighTicks(void);

/**
 * @brief 获取 NY8 DAT 引脚实时电平。
 * @retval uint8_t 0=低电平，1=高电平。
 */
uint8_t Drv_NY8_Lamp_Debug_GetPinLevel(void);

/**
 * @brief 获取 NY8 DAT 边沿计数（8bit滚动）。
 * @retval uint8_t 检测到的电平翻转次数。
 */
uint8_t Drv_NY8_Lamp_Debug_GetEdgeCount(void);

#endif
