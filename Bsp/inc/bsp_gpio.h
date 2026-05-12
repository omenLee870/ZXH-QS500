/**
 * @file bsp_gpio.h
 * @brief BSP GPIO 配置检查与初始化接口。
 * @note 本头文件依赖 sys_config.h 中选中的 target_xxx.h，编译期检查目标板必须提供的引脚宏。
 */
#ifndef __BSP_GPIO_H
#define __BSP_GPIO_H

#include "ciu32f003_std.h"
#include "sys_config.h"

/* 产品配置完整性检查（由 target_xxx.h 提供）。
 * 如果新增目标板遗漏关键引脚定义，会在编译期直接报错，避免运行期才发现外设不可用。
 */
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

/* 可选：将 SM16306 的各引脚独立到不同端口（未定义时回退到旧方案）。
 * 老项目通常按 GPIO_SM_PORT_A/GPIO_SM_PORT_B 分组；新板型可单独指定 CLK/LE/SDI/OE 端口。
 */
#ifndef GPIO_SM_CLK_PORT
#define GPIO_SM_CLK_PORT GPIO_SM_PORT_A
#endif
#ifndef GPIO_SM_LE_PORT
#define GPIO_SM_LE_PORT  GPIO_SM_PORT_A
#endif
#ifndef GPIO_SM_SDI_PORT
#define GPIO_SM_SDI_PORT GPIO_SM_PORT_B
#endif
#ifndef GPIO_SM_OE_PORT
#define GPIO_SM_OE_PORT  GPIO_SM_PORT_A
#endif

/* 可选：部分板型 OE 非 MCU 直控，可关闭 GPIO 控制。 */
#ifndef FEATURE_SM_OE_GPIO
#define FEATURE_SM_OE_GPIO (1U)
#endif
#ifndef FEATURE_QS500_NY8_LAMP
#define FEATURE_QS500_NY8_LAMP (0U)
#endif
#ifndef FEATURE_QS500_NFC_WS1850
#define FEATURE_QS500_NFC_WS1850 (0U)
#endif

/* 可选：是否启用 GPIO 扫描组选通（TLGX=1，QS500 初期可设为0）。
 * 关闭后，显示扫描组选通可以由其它硬件路径或驱动输出位完成。
 */
#ifndef FEATURE_GPIO_SCAN
#define FEATURE_GPIO_SCAN (1U)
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
#if FEATURE_QS500_NY8_LAMP
    #ifndef GPIO_NY8_DAT_PORT
    #error "GPIO_NY8_DAT_PORT is required when FEATURE_QS500_NY8_LAMP=1."
    #endif
    #ifndef GPIO_NY8_DAT_PIN
    #error "GPIO_NY8_DAT_PIN is required when FEATURE_QS500_NY8_LAMP=1."
    #endif
#endif
#if FEATURE_QS500_NFC_WS1850
    #ifndef GPIO_NFC_RST_PORT
    #error "GPIO_NFC_RST_PORT is required when FEATURE_QS500_NFC_WS1850=1."
    #endif
    #ifndef GPIO_NFC_RST_PIN
    #error "GPIO_NFC_RST_PIN is required when FEATURE_QS500_NFC_WS1850=1."
    #endif
    #ifndef GPIO_NFC_SCL_PORT
    #error "GPIO_NFC_SCL_PORT is required when FEATURE_QS500_NFC_WS1850=1."
    #endif
    #ifndef GPIO_NFC_SCL_PIN
    #error "GPIO_NFC_SCL_PIN is required when FEATURE_QS500_NFC_WS1850=1."
    #endif
    #ifndef GPIO_NFC_SDA_PORT
    #error "GPIO_NFC_SDA_PORT is required when FEATURE_QS500_NFC_WS1850=1."
    #endif
    #ifndef GPIO_NFC_SDA_PIN
    #error "GPIO_NFC_SDA_PIN is required when FEATURE_QS500_NFC_WS1850=1."
    #endif
#endif

/* 函数声明 */
/**
 * @brief 初始化工程所需 GPIO 引脚。
 */
void BSP_GPIO_Init(void);

#endif
