#ifndef __BSP_GPIO_H
#define __BSP_GPIO_H

#include "ciu32f003_std.h"
#include "sys_config.h"

/* 产品配置完整性检查（由 target_xxx.h 提供） */
#ifndef GPIO_SM_PORT_A
#error "GPIO_SM_PORT_A is not defined in target config."
#endif
#ifndef GPIO_SM_PORT_B
#error "GPIO_SM_PORT_B is not defined in target config."
#endif
#ifndef PIN_SM_CLK
#error "PIN_SM_CLK is not defined in target config."
#endif
#ifndef PIN_SM_LE
#error "PIN_SM_LE is not defined in target config."
#endif
#ifndef PIN_SM_SDI
#error "PIN_SM_SDI is not defined in target config."
#endif
#ifndef PIN_SM_OE
#error "PIN_SM_OE is not defined in target config."
#endif
#ifndef GPIO_YXT_PORT
#error "GPIO_YXT_PORT is not defined in target config."
#endif
#ifndef GPIO_YXT_PIN
#error "GPIO_YXT_PIN is not defined in target config."
#endif
#ifndef GPIO_SCAN_PORT
#error "GPIO_SCAN_PORT is not defined in target config."
#endif
#ifndef GPIO_SCAN_A_PIN
#error "GPIO_SCAN_A_PIN is not defined in target config."
#endif
#ifndef GPIO_SCAN_B_PIN
#error "GPIO_SCAN_B_PIN is not defined in target config."
#endif
#ifndef GPIO_SCAN_C_PIN
#error "GPIO_SCAN_C_PIN is not defined in target config."
#endif
#ifndef GPIO_HEADLIGHT_PORT
#error "GPIO_HEADLIGHT_PORT is not defined in target config."
#endif
#ifndef GPIO_HEADLIGHT_PIN
#error "GPIO_HEADLIGHT_PIN is not defined in target config."
#endif
#ifndef GPIO_ADC_PORT
#error "GPIO_ADC_PORT is not defined in target config."
#endif
#ifndef GPIO_ADC_PIN
#error "GPIO_ADC_PIN is not defined in target config."
#endif
#ifndef ADC_LIGHT_CH
#error "ADC_LIGHT_CH is not defined in target config."
#endif

/* 函数声明 */
void BSP_GPIO_Init(void);

#endif
