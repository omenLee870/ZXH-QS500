#ifndef __TARGET_REQUIREMENTS_H
#define __TARGET_REQUIREMENTS_H

/* 必选：产品标识 */
#ifndef TARGET_NAME
#error "TARGET_NAME is required in target config."
#endif

/* 必选：功能开关 */
#ifndef FEATURE_YXT_COMM
#error "FEATURE_YXT_COMM is required in target config."
#endif
#ifndef FEATURE_LIGHT_SENSOR_ADC
#error "FEATURE_LIGHT_SENSOR_ADC is required in target config."
#endif
#ifndef FEATURE_HEADLIGHT_CONTROL
#error "FEATURE_HEADLIGHT_CONTROL is required in target config."
#endif

/* 必选：协议与YXT参数 */
#ifndef YXT_PROTOCOL_SELECT
#error "YXT_PROTOCOL_SELECT is required in target config."
#endif
#ifndef YXT_COMM_TIMEOUT_MS
#error "YXT_COMM_TIMEOUT_MS is required in target config."
#endif
#ifndef YXT_COMM_RECOVER_VALID_FRAMES
#error "YXT_COMM_RECOVER_VALID_FRAMES is required in target config."
#endif
#ifndef C_YXT_SPEED
#error "C_YXT_SPEED is required in target config."
#endif
#ifndef R_YXT_SPEED_SET
#error "R_YXT_SPEED_SET is required in target config."
#endif

/* 必选：滤波/分档参数 */
#ifndef SPEED_FILTER_ALPHA
#error "SPEED_FILTER_ALPHA is required in target config."
#endif
#ifndef SPEED_ZERO_LOCK_X100
#error "SPEED_ZERO_LOCK_X100 is required in target config."
#endif
#ifndef SPEED_ZERO_CONFIRM_COUNT
#error "SPEED_ZERO_CONFIRM_COUNT is required in target config."
#endif
#ifndef SOC_FILTER_INIT_COUNT
#error "SOC_FILTER_INIT_COUNT is required in target config."
#endif
#ifndef SOC_FILTER_COUNT
#error "SOC_FILTER_COUNT is required in target config."
#endif
#ifndef SOC_LEVEL_1_LIMIT
#error "SOC_LEVEL_1_LIMIT is required in target config."
#endif
#ifndef SOC_LEVEL_2_LIMIT
#error "SOC_LEVEL_2_LIMIT is required in target config."
#endif
#ifndef SOC_LEVEL_3_LIMIT
#error "SOC_LEVEL_3_LIMIT is required in target config."
#endif
#ifndef SOC_LEVEL_4_LIMIT
#error "SOC_LEVEL_4_LIMIT is required in target config."
#endif
#ifndef SOC_LEVEL_5_LIMIT
#error "SOC_LEVEL_5_LIMIT is required in target config."
#endif

/* 必选：引脚映射 */
#ifndef GPIO_SM_PORT_A
#error "GPIO_SM_PORT_A is required in target config."
#endif
#ifndef GPIO_SM_PORT_B
#error "GPIO_SM_PORT_B is required in target config."
#endif
#ifndef PIN_SM_CLK
#error "PIN_SM_CLK is required in target config."
#endif
#ifndef PIN_SM_LE
#error "PIN_SM_LE is required in target config."
#endif
#ifndef PIN_SM_SDI
#error "PIN_SM_SDI is required in target config."
#endif
#ifndef PIN_SM_OE
#error "PIN_SM_OE is required in target config."
#endif
#ifndef GPIO_YXT_PORT
#error "GPIO_YXT_PORT is required in target config."
#endif
#ifndef GPIO_YXT_PIN
#error "GPIO_YXT_PIN is required in target config."
#endif
#ifndef FEATURE_GPIO_SCAN
#define FEATURE_GPIO_SCAN (1U)
#endif
#if FEATURE_GPIO_SCAN
    #ifndef GPIO_SCAN_PORT
    #error "GPIO_SCAN_PORT is required in target config when FEATURE_GPIO_SCAN=1."
    #endif
    #ifndef GPIO_SCAN_A_PIN
    #error "GPIO_SCAN_A_PIN is required in target config when FEATURE_GPIO_SCAN=1."
    #endif
    #ifndef GPIO_SCAN_B_PIN
    #error "GPIO_SCAN_B_PIN is required in target config when FEATURE_GPIO_SCAN=1."
    #endif
    #ifndef GPIO_SCAN_C_PIN
    #error "GPIO_SCAN_C_PIN is required in target config when FEATURE_GPIO_SCAN=1."
    #endif
#endif
#ifndef GPIO_HEADLIGHT_PORT
#error "GPIO_HEADLIGHT_PORT is required in target config."
#endif
#ifndef GPIO_HEADLIGHT_PIN
#error "GPIO_HEADLIGHT_PIN is required in target config."
#endif
#ifndef GPIO_ADC_PORT
#error "GPIO_ADC_PORT is required in target config."
#endif
#ifndef GPIO_ADC_PIN
#error "GPIO_ADC_PIN is required in target config."
#endif
#ifndef ADC_LIGHT_CH
#error "ADC_LIGHT_CH is required in target config."
#endif
/* 可选：QS500 WS1850 NFC（默认关闭） */
#ifndef FEATURE_QS500_NFC_WS1850
#define FEATURE_QS500_NFC_WS1850        (0U)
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

/* 必选：UI与大灯策略参数 */
#ifndef UI_POWERON_SELFTEST_DURATION_MS
#error "UI_POWERON_SELFTEST_DURATION_MS is required in target config."
#endif
#ifndef UI_SHOW_LIGHT_VOLTAGE
#error "UI_SHOW_LIGHT_VOLTAGE is required in target config."
#endif
#ifndef UI_LIGHT_VOLTAGE_FILTER_ALPHA
#error "UI_LIGHT_VOLTAGE_FILTER_ALPHA is required in target config."
#endif
#ifndef UI_BOOT_SOC_ONLY
#error "UI_BOOT_SOC_ONLY is required in target config."
#endif
#ifndef UI_BOOT_SPEED_START
#error "UI_BOOT_SPEED_START is required in target config."
#endif
#ifndef UI_BOOT_SOC_START
#error "UI_BOOT_SOC_START is required in target config."
#endif
#ifndef UI_BOOT_SPEED_STEP
#error "UI_BOOT_SPEED_STEP is required in target config."
#endif
#ifndef UI_BOOT_SPEED_STEP_TICKS
#error "UI_BOOT_SPEED_STEP_TICKS is required in target config."
#endif
#ifndef UI_BOOT_SOC_STEP_TICKS
#error "UI_BOOT_SOC_STEP_TICKS is required in target config."
#endif
#ifndef UI_BOOT_SOC_FAST_TICKS
#error "UI_BOOT_SOC_FAST_TICKS is required in target config."
#endif
#ifndef UI_BOOT_SOC_FAST_DELTA
#error "UI_BOOT_SOC_FAST_DELTA is required in target config."
#endif
#ifndef UI_BOOT_SOC_FAST_STEP
#error "UI_BOOT_SOC_FAST_STEP is required in target config."
#endif
#ifndef UI_BOOT_SOC_HOLD_MS
#error "UI_BOOT_SOC_HOLD_MS is required in target config."
#endif
#ifndef HEADLIGHT_ON_THRESHOLD_MV
#error "HEADLIGHT_ON_THRESHOLD_MV is required in target config."
#endif
#ifndef HEADLIGHT_OFF_THRESHOLD_MV
#error "HEADLIGHT_OFF_THRESHOLD_MV is required in target config."
#endif
#ifndef HEADLIGHT_OFF_DELAY_MS
#error "HEADLIGHT_OFF_DELAY_MS is required in target config."
#endif

#endif
