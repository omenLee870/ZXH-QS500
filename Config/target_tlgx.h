#ifndef __TARGET_TLGX_H
#define __TARGET_TLGX_H

/**
 * @file target_tlgx.h
 * @brief TLGX 量产基线目标配置。
 *
 * 本文件集中描述 TLGX 板级引脚、协议版本、滤波参数、UI 启动动画和大灯策略。
 * 其他模块只包含 sys_config.h，不直接包含本文件。
 */

/* =========================
 * TLGX 仪表产品配置（当前量产基线）
 * 后续新增仪表时，复制此文件改宏即可。
 * ========================= */

/* --- 产品标识 --- */
#define TARGET_NAME                     "TLGX"

/* --- 功能开关（1=启用，0=关闭） ---
 * TLGX 基线启用一线通、光敏 ADC 和自动大灯控制。
 */
#define FEATURE_YXT_COMM                (1U)
#define FEATURE_LIGHT_SENSOR_ADC        (1U)
#define FEATURE_HEADLIGHT_CONTROL       (1U)
/* TLGX 当前不启用 ODO/TRIP 速度积分持久化模块。 */
#define FEATURE_QS500_ODO               (0U)

/* --- 驱动/协议配置 ---
 * 三个协议编号由 yxt_proto.c 识别，YXT_PROTOCOL_SELECT 决定本目标实际解析分支。
 */
/* 一线通协议版本选择 */
#define YXT_PROTOCOL_Y34B_20221224      (1U)
#define YXT_PROTOCOL_SHARE_V11          (2U)
#define YXT_PROTOCOL_YADEA_V10          (3U)

/* 当前默认切换为共享 1.1 协议；如需回退 Y34B，改为 YXT_PROTOCOL_Y34B_20221224 */
#ifndef YXT_PROTOCOL_SELECT
#define YXT_PROTOCOL_SELECT             YXT_PROTOCOL_SHARE_V11
#endif
/* 一线通通信策略 */
#define YXT_COMM_TIMEOUT_MS             (3000U)
#define YXT_COMM_RECOVER_VALID_FRAMES   (3U)
/* 一线通速度换算参数 */
#define C_YXT_SPEED                     (18U)
#define R_YXT_SPEED_SET                 (9U)
/* 一线通滤波/消抖参数：速度采用一阶低通，SOC 在显示边界做防抖。 */
#define SPEED_FILTER_ALPHA              (5U)
#define SPEED_ZERO_LOCK_X100            (60U)
#define SPEED_ZERO_CONFIRM_COUNT        (3U)
#define SOC_FILTER_INIT_COUNT           (3U)
#define SOC_FILTER_COUNT                (15U)
/* SOC显示滞回（单位 %，防边界抖动） */
#define SOC_DISPLAY_HYSTERESIS_PCT      (1U)
/* SOC 分档阈值（单位 %） */
#define SOC_LEVEL_1_LIMIT               (20U)
#define SOC_LEVEL_2_LIMIT               (40U)
#define SOC_LEVEL_3_LIMIT               (60U)
#define SOC_LEVEL_4_LIMIT               (80U)
#define SOC_LEVEL_5_LIMIT               (100U)

/* --- 引脚映射配置 --- */
/* SM16306 显示驱动引脚，TLGX 使用 PA/PB 两组 GPIO 输出 CLK/LE/SDI/OE。 */
#define GPIO_SM_PORT_A                  GPIOA
#define GPIO_SM_PORT_B                  GPIOB
#define PIN_SM_CLK                      GPIO_PIN_0  /* PA0 */
#define PIN_SM_LE                       GPIO_PIN_1  /* PA1 */
#define PIN_SM_SDI                      GPIO_PIN_0  /* PB0 */
#define PIN_SM_OE                       GPIO_PIN_6  /* PA6 */

/* 一线通采样输入，定时器中断每 100us 读取一次该引脚。 */
#define GPIO_YXT_PORT                   GPIOA
#define GPIO_YXT_PIN                    GPIO_PIN_7
/* TLGX 量产基线沿用历史反相采样 */
#define YXT_INPUT_INVERTED              (1U)
/* TLGX 不使用 NY8 灯测 DAT 输入 */
#define FEATURE_QS500_NY8_LAMP          (0U)
/* TLGX 不使用 WS1850 NFC */
#define FEATURE_QS500_NFC_WS1850        (0U)

/* 扫描组供电控制：COM 端由 PMOS 控制，显示扫描任务按组切换 A/B/C。 */
#define FEATURE_GPIO_SCAN               (1U)
#define GPIO_SCAN_PORT                  GPIOB
#define GPIO_SCAN_A_PIN                 GPIO_PIN_1
#define GPIO_SCAN_B_PIN                 GPIO_PIN_2
#define GPIO_SCAN_C_PIN                 GPIO_PIN_3

/* 大灯控制输出脚，由 App_Headlight_Control_Task() 根据光敏电压驱动。 */
#define GPIO_HEADLIGHT_PORT             GPIOB
#define GPIO_HEADLIGHT_PIN              GPIO_PIN_4

/* ADC 光敏采样通道，用于自动大灯阈值判断。 */
#define GPIO_ADC_PORT                   GPIOA
#define GPIO_ADC_PIN                    GPIO_PIN_4
#define ADC_LIGHT_CH                    ADC_CHANNEL_2

/* --- 业务/APP配置 --- */
/* UI 上电/显示策略：控制自检时长、速度/SOC 开机动画和保持时间。 */
#define UI_POWERON_SELFTEST_DURATION_MS (1500U)
#define UI_SHOW_LIGHT_VOLTAGE           (0U)
#define UI_LIGHT_VOLTAGE_FILTER_ALPHA   (16U)
/* 开机阶段是否只做SOC动画（1=只做SOC，0=速度+SOC都做动画） */
#define UI_BOOT_SOC_ONLY               (1U)
#define UI_BOOT_SPEED_START            (25U)
#define UI_BOOT_SOC_START              (6U)
#define UI_BOOT_SPEED_STEP             (3U)
#define UI_BOOT_SPEED_STEP_TICKS       (3U)
#define UI_BOOT_SOC_STEP_TICKS         (8U)
#define UI_BOOT_SOC_FAST_TICKS         (2U)
#define UI_BOOT_SOC_FAST_DELTA         (3U)
#define UI_BOOT_SOC_FAST_STEP          (2U)
#define UI_BOOT_SOC_HOLD_MS            (1000U)
/* 自动大灯阈值（单位 mV）：低于 ON 阈值开灯，高于 OFF 阈值并延时后关灯。 */
#define HEADLIGHT_ON_THRESHOLD_MV      (1400U)
#define HEADLIGHT_OFF_THRESHOLD_MV     (2000U)
#define HEADLIGHT_OFF_DELAY_MS         (5000U)

#endif
