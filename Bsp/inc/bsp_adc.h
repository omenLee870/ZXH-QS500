#ifndef __BSP_ADC_H
#define __BSP_ADC_H

#include "ciu32f003_std.h"
#include "sys_config.h"

/* 产品配置完整性检查（由 target_xxx.h 提供） */
#ifndef ADC_LIGHT_CH
#error "ADC_LIGHT_CH is not defined in target config."
#endif

/* 兼容旧宏命名 */
#define LIGHT_SENSOR_ADC_CH    ADC_LIGHT_CH

/* 函数声明 */
void BSP_ADC_Init(void);
uint16_t BSP_ADC_ReadValue(void);
void BSP_ADC_Software_Calibrate(void);
void tim3_init(void);
// uint32_t bsp_adc_get_adcvalue(void);
uint32_t bsp_adc_get_filtered_voltage(void);

/* QS500 电池电量链路（按100ms节拍调用） */
void bsp_adc_battery_update_100ms(void);
uint16_t bsp_adc_get_battery_voltage_10mv(void);
uint8_t bsp_adc_get_battery_set(void);       /* 0=48V,1=60V,2=72V */
uint8_t bsp_adc_get_battery_level(void);     /* 0..4 */
uint8_t bsp_adc_get_qs500_soc_state(void);   /* 0..6, 对应UI_SOC_* */

#endif
