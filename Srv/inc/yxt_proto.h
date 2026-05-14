#ifndef __YXT_PROTO_H
#define __YXT_PROTO_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @file yxt_proto.h
 * @brief 一线通 YXT 协议解码对外接口。
 *
 * 定时器中断负责调用 YXT_Sampling_Handler() 采样单线电平；
 * 调度器负责调用 YXT_Decode_Task() 将完整帧解析成 g_yxt_data。
 */

/**
 * @brief 一线通协议解码后的业务数据。
 *
 * UI 层只读取该结构体，不直接关心一线通帧格式、位宽判断或校验过程。
 */
typedef struct {
    uint8_t  speed;              /* 速度，单位 km/h，已经滤波并取整。 */
    uint8_t  gear;               /* 档位显示值，协议解析后再按目标规则映射。 */
    uint8_t  soc_percent;        /* SOC 原始百分比 0~100（用于三位 SOC 数码显示）。 */
    uint8_t  soc;                /* SOC 显示状态，不是原始百分比，具体含义见 yxt_proto.c。 */
    uint16_t current_ma;         /* 电流字段，当前预留给后续协议扩展。 */
    bool     is_parking;         /* P 档状态。 */
    bool     is_reverse;         /* R 档状态。 */
    bool     is_under_vol;       /* 欠压状态。 */
    bool     is_brake;           /* 刹车状态。 */
    bool     is_tcs;             /* TCS 状态（由协议状态位映射）。 */
    bool     is_motor_fault;     /* 电机故障状态。 */
    bool     is_controller_fault; /* 控制器故障状态。 */
    bool     is_throttle_fault;  /* 转把故障状态。 */
    bool     is_online;          /* 通信在线状态，超时或恢复防抖由协议任务维护。 */
} YXT_Data_t;

/* 一线通解析后的全局业务数据，供 UI 和应用任务读取。 */
extern YXT_Data_t g_yxt_data;

/**
 * @brief 一线通协议初始化入口。
 */
void YXT_Protocol_Init(void);

/**
 * @brief 一线通采样入口，由 100us 定时器中断调用。
 */
void YXT_Sampling_Handler(void);

/**
 * @brief 一线通解码任务，由调度器周期调用。
 */
void YXT_Decode_Task(void);

#endif
