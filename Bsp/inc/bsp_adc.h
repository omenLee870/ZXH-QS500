/**
 * @file bsp_adc.h
 * @brief BSP ADC 采样与电池电量接口。
 */
#ifndef __BSP_ADC_H
#define __BSP_ADC_H

#include "ciu32f003_std.h"
#include "sys_config.h"

/* 产品配置完整性检查（由 target_xxx.h 提供）。 */
#ifndef ADC_LIGHT_CH
#error "ADC_LIGHT_CH is not defined in target config."
#endif

/* 兼容旧宏命名。 */
#define LIGHT_SENSOR_ADC_CH    ADC_LIGHT_CH

/* 函数声明 */
/**
 * @brief 初始化 ADC 外设及触发方式。
 */
void BSP_ADC_Init(void);

/**
 * @brief 软件触发读取一次 ADC 原始值。
 * @retval uint16_t ADC 原始转换值。
 */
uint16_t BSP_ADC_ReadValue(void);

/**
 * @brief 执行 ADC 软件校准。
 */
void BSP_ADC_Software_Calibrate(void);

/**
 * @brief 初始化 TIM3 作为旧 ADC 链路触发源。
 */
void tim3_init(void);

/**
 * @brief 获取滤波后的 ADC 引脚电压。
 * @retval uint32_t 电压值，单位 mV。
 */
uint32_t bsp_adc_get_filtered_voltage(void);

/* QS500 电池电量链路（按100ms节拍调用）。 */
/**
 * @brief QS500 电池电量周期更新任务。
 *
 * 该任务由调度器按 100ms 调用，内部完成 ADC 采样、VBGR 反算 VDD、
 * 电池分压换算、自动 48/60/72V 档位识别以及电量等级防抖。
 */
void bsp_adc_battery_update_100ms(void);
/**
 * @brief QS500 电池电量快速收敛更新（用于上电自检阶段）。
 *
 * 该接口会立即采样并更新电池电压、电压档位和电量等级，
 * 跳过常规 100ms 任务中的长窗口等待，确保自检阶段也能快速显示真实电量格。
 */
void bsp_adc_battery_force_update_fast(void);

/**
 * @brief 获取当前电池电压。
 * @retval uint16_t 电池电压，单位 10mV。
 */
uint16_t bsp_adc_get_battery_voltage_10mv(void);

/**
 * @brief 获取电池系统档位。
 * @retval uint8_t 0=48V，1=60V，2=72V。
 */
uint8_t bsp_adc_get_battery_set(void);       /* 0=48V,1=60V,2=72V */

/**
 * @brief 获取当前电量等级。
 * @retval uint8_t 电量等级 0..5。
 */
uint8_t bsp_adc_get_battery_level(void);     /* 0..5 */

/**
 * @brief 获取 UI 使用的 SOC 显示状态。
 * @retval uint8_t 0..6，对应 UI_SOC_* 状态。
 */
uint8_t bsp_adc_get_qs500_soc_state(void);   /* 0..6, 对应UI_SOC_* */

#endif
