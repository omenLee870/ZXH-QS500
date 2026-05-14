#ifndef __TARGET_QS500_H
#define __TARGET_QS500_H

/**
 * @file target_qs500.h
 * @brief QS500 定制款目标配置。
 *
 * 本文件集中描述 QS500 的板级引脚、显示级联顺序、NY8 灯测输入、WS1850 NFC、
 * ADC 电门电量采样、启动动画和业务策略。所有数值宏只在配置层定义，
 * 具体执行逻辑分别在 Bsp/Drv/App/Srv 中实现。
 */

/* =========================
 * QS500 仪表产品配置（第一阶段：配置层起板）
 * 来源：QS500 网表 + 原理图 V1.1
 * 说明：已确认映射先落地；未确认项先占位并关闭相关功能。
 * ========================= */

#define TARGET_NAME                     "QS500"

/* --- 功能开关（1=启用，0=关闭） ---
 * QS500 当前启用一线通和 ADC 电门电量；自动大灯功能关闭。
 */
#define FEATURE_YXT_COMM                (1U)
/* QS500 使用 ADC 采样“电门电量”并映射电量显示 */
#define FEATURE_LIGHT_SENSOR_ADC        (1U)
#define FEATURE_HEADLIGHT_CONTROL       (0U)
/* QS500 启用基于速度积分的 ODO/TRIP 框架。 */
#define FEATURE_QS500_ODO               (1U)

/* --- 驱动/协议配置 ---
 * QS500 当前选择雅迪 1.0 一线通协议，解码分支在 yxt_proto.c 中由该宏决定。
 */
#define YXT_PROTOCOL_Y34B_20221224      (1U)
#define YXT_PROTOCOL_SHARE_V11          (2U)
#define YXT_PROTOCOL_YADEA_V10          (3U)
#define YXT_PROTOCOL_SELECT             YXT_PROTOCOL_YADEA_V10
/* 一线通通信策略 */
#define YXT_COMM_TIMEOUT_MS             (3000U)
#define YXT_COMM_RECOVER_VALID_FRAMES   (3U)
/* 一线通速度换算参数 */
#define C_YXT_SPEED                     (18U)
#define R_YXT_SPEED_SET                 (9U)
/* 一线通滤波/消抖参数：控制速度响应、停车归零和 SOC 防抖。 */
#define SPEED_FILTER_ALPHA              (5U)
#define SPEED_ZERO_LOCK_X100            (60U)
#define SPEED_ZERO_CONFIRM_COUNT        (3U)
#define SOC_FILTER_INIT_COUNT           (3U)
#define SOC_FILTER_COUNT                (15U)
/* SOC 分档阈值（单位 %） */
#define SOC_LEVEL_1_LIMIT               (20U)
#define SOC_LEVEL_2_LIMIT               (40U)
#define SOC_LEVEL_3_LIMIT               (60U)
#define SOC_LEVEL_4_LIMIT               (80U)
#define SOC_LEVEL_5_LIMIT               (100U)
/* 速度限幅策略（手动代码配置，不走协议位）：
 * SPEED_LIMIT_MANUAL_MODE:
 * 0 = 解除限速（直接 99）
 * 1 = 限速（按档位上限）
 */
#define SPEED_LIMIT_MANUAL_MODE          (0U)
#define SPEED_VALUE_MAX_LEVEL_0          (25U)
#define SPEED_VALUE_MAX_LEVEL_1          (28U)
#define SPEED_VALUE_MAX_LEVEL_2          (36U)
#define SPEED_VALUE_MAX_LEVEL_3          (42U)
#define SPEED_VALUE_MAX_LEVEL_4          (42U)

/* --- 引脚映射配置 --- */
/* SM16306（V1.1 已确认）
 * SDI -> PA5
 * CLK -> PA3
 * LE  -> PA4
 * OE  -> 低有效，且与 NRST/PC0 通过 R44 复用
 */
#define GPIO_SM_PORT_A                  GPIOA
#define GPIO_SM_PORT_B                  GPIOA
#define PIN_SM_CLK                      GPIO_PIN_3  /* PA3 */
#define PIN_SM_LE                       GPIO_PIN_4  /* PA4 */
#define PIN_SM_SDI                      GPIO_PIN_5  /* PA5 */
#define PIN_SM_OE                       GPIO_PIN_0  /* PC0/NRST 复用位 */

#define GPIO_SM_CLK_PORT                GPIOA
#define GPIO_SM_LE_PORT                 GPIOA
#define GPIO_SM_SDI_PORT                GPIOA
#define GPIO_SM_OE_PORT                 GPIOC
/* 说明：
 * 1) SM16306 数据手册确认：OE 低电平使能输出，高电平关闭输出。
 * 2) 本板 OE 与 PC0/NRST 通过 R44 复用；要实现软件控制 OE，需要芯片配置为 PC0=GPIO 模式。
 */
#define FEATURE_SM_OE_GPIO              (1U)
/* QS500 通过 U7 的 OUT3-13/14/15 控制 DA/DB/DC 组选通。 */
#define FEATURE_QS500_SM_SCAN           (1U)
#define QS500_SCAN_SEL_DA               (1U << 13)
#define QS500_SCAN_SEL_DB               (1U << 14)
#define QS500_SCAN_SEL_DC               (1U << 15)
#define QS500_SCAN_SEL_MASK             (QS500_SCAN_SEL_DA | QS500_SCAN_SEL_DB | QS500_SCAN_SEL_DC)
/* 16306 级联顺序：0 表示 U7->U2->U4，1 表示 U4->U2->U7。 */
#define QS500_SM_CHAIN_ORDER            (0U)
/* 扫描消影：每次切组前先发送“全组关闭”帧。 */
#define FEATURE_QS500_SCAN_BLANKING     (1U)

/* 一线通采样输入（已确认：MCU-YXT -> PB5），由 TIM1 100us 中断采样。 */
#define GPIO_YXT_PORT                   GPIOB
#define GPIO_YXT_PIN                    GPIO_PIN_5
/* 上电先将 YXT 引脚输出低电平，保持指定时间后再切回输入通信。 */
#define YXT_BOOT_PULL_LOW_MS            (1000U)
/* QS500 实板链路按非反相处理 */
#define YXT_INPUT_INVERTED              (0U)

/* 灯测IC（NY8A051H）DAT 输入（U6.PB2 -> U3.DAT） */
#define FEATURE_QS500_NY8_LAMP          (1U)
#define GPIO_NY8_DAT_PORT               GPIOB
#define GPIO_NY8_DAT_PIN                GPIO_PIN_7
/* NY8 DAT 输入上下拉：示例工程按下拉输入工作。 */
#define NY8_DAT_GPIO_PULL               GPIO_PULLDOWN
/* DAT 解码参数（100us采样周期）
 * 协议：5ms低 + 250us高 同步头，后跟6bit数据（bit5先发）
 * 0: 500us低 + 250us高
 * 1: 250us低 + 500us高
 */
#define NY8_SYNC_LOW_MIN_TICKS          (40U)
#define NY8_SYNC_LOW_MAX_TICKS          (65U)
#define NY8_SYNC_HIGH_MIN_TICKS         (2U)
#define NY8_SYNC_HIGH_MAX_TICKS         (5U)
#define NY8_BIT_SHORT_MIN_TICKS         (2U)
#define NY8_BIT_SHORT_MAX_TICKS         (4U)
#define NY8_BIT_LONG_MIN_TICKS          (4U)
#define NY8_BIT_LONG_MAX_TICKS          (7U)
#define NY8_DAT_TIMEOUT_MS              (60U)   /* 开关有效期：5ms周期上报，超60ms无帧判关灯/离线 */
#define NY8_DAT_ACTIVE_HIGH             (1U)    /* bit=1 对应高电平 */
/* NY8 原始帧位映射：宏值为 frame 中真实二进制 bit 位号。
 * 实测帧值：左转=0x10，右转=0x08，大灯=0x04，示廓=0x01，雾灯=0x20。
 */
#define NY8_DAT_MARKER_BIT              (0U)    /* 000001 */
#define NY8_DAT_HEADLIGHT_BIT           (2U)    /* 000100 */
#define NY8_DAT_LEFT_BIT                (4U)    /* 010000 */
#define NY8_DAT_RIGHT_BIT               (3U)    /* 001000 */
#define NY8_DAT_FOG_BIT                 (5U)    /* 100000 */

/* NFC（WS1850T）I2C 接口与复位脚
 * 网表：PB3=SCL，PB4=SDA，PA0=NRSTPD（用于WS1850复位）
 * 驱动层使用软件 I2C 访问寄存器，应用层使用读到的 UID 做白名单匹配。
 */
#define FEATURE_QS500_NFC_WS1850        (0U)
#define GPIO_NFC_RST_PORT               GPIOA
#define GPIO_NFC_RST_PIN                GPIO_PIN_0
#define GPIO_NFC_SCL_PORT               GPIOB
#define GPIO_NFC_SCL_PIN                GPIO_PIN_3
#define GPIO_NFC_SDA_PORT               GPIOB
#define GPIO_NFC_SDA_PIN                GPIO_PIN_4
/* WS1850 bit-bang I2C/时序参数 */
#define WS1850_I2C_DELAY_US             (2U)
#define WS1850_RESET_LOW_MS             (1U)
#define WS1850_RESET_RECOVER_MS         (5U)
#define WS1850_POLL_INTERVAL_MS         (200U)
#define WS1850_CARD_POLL_INTERVAL_MS    (60U)
#define WS1850_CARD_LOST_TIMEOUT_MS     (500U)
#define WS1850_PROTOCOL_TYPE_A          (1U)
#define WS1850_PROTOCOL_TYPE_B          (2U)
#define WS1850_PROTOCOL_SELECT          WS1850_PROTOCOL_TYPE_A
/* NFC 学卡/匹配业务参数，App_NFC_Task() 用于控制学习窗口和匹配防抖。 */
#define WS1850_LEARN_MODE_TIMEOUT_MS    (30000U)
#define WS1850_MATCH_DEBOUNCE_COUNT     (3U)
#define WS1850_UNMATCH_DEBOUNCE_COUNT   (3U)
#define WS1850_CMD_PULSE_MS             (300U)
/* BSP Flash 业务参数区：保留末页 512B (0x5E00~0x5FFF)，当前用于 NFC 白名单持久化。 */
#define BSP_FLASH_PAGE_SIZE             (512U)
#define BSP_FLASH_USER_START_ADDR       (0x00005E00UL)
#define BSP_FLASH_USER_SIZE             (BSP_FLASH_PAGE_SIZE)
/* ODO/TRIP 存储参数：
 * 与 NFC 共用同一页，通过偏移分区避免互相覆盖。
 */
#define APP_ODO_FLASH_OFFSET            (128U)
#define APP_ODO_SAVE_STEP_01KM          (1U)      /* 每0.1km置位保存请求，实际写入仅在OFF/显式请求 */
#define APP_ODO_PERIODIC_SAVE_MS        (300000UL)/* 持续上电时，待保存里程每5分钟落盘一次 */
/* 可调射频参数（沿用旧工程默认） */
#define WS1850_CFG_GSN                  (0x88U)
#define WS1850_CFG_CWGSP                (0x20U)

/* 扫描组供电控制（待第二阶段驱动适配）
 * QS500 扫描路径与 TLGX 不同，第一阶段先关闭 GPIO 扫描控制。
 */
#define FEATURE_GPIO_SCAN               (0U)
#define GPIO_SCAN_PORT                  GPIOA
#define GPIO_SCAN_A_PIN                 GPIO_PIN_0
#define GPIO_SCAN_B_PIN                 GPIO_PIN_1
#define GPIO_SCAN_C_PIN                 GPIO_PIN_2

/* 大灯控制（待确认，当前功能已关闭） */
#define GPIO_HEADLIGHT_PORT             GPIOA
#define GPIO_HEADLIGHT_PIN              GPIO_PIN_0

/* ADC 电门电量采样（ACCJC -> PB0 -> ADC_IN7） */
#define GPIO_ADC_PORT                   GPIOB
#define GPIO_ADC_PIN                    GPIO_PIN_0
#define ADC_LIGHT_CH                    ADC_CHANNEL_7
/* 电量格来源选择：
 * 0 = 使用一线通 YXT 的 SOC 分档；
 * 1 = 使用 ADC 电池电压换算后的 SOC 分档。
 * 说明：ACC 上下电检测仍始终走 ADC，不受该宏影响。
 */
#define FEATURE_QS500_BATT_FROM_ADC     (1U)
/* 按老项目方案：VBGR 反算 VDD + 分压比 + 自动电压档位。 */
#define FEATURE_QS500_SOC_FROM_ADC      (1U)
/* DYQH（PC1）电压档位输入策略：
 * 外部上拉 5V，检测为高电平时固定 60V 档位；
 * 检测为低电平时默认固定 72V 档位；
 * ADC 自动判档（48/60/72）作为预留功能，通过开关宏按需启用。
 */
#define FEATURE_QS500_DYQH_FORCE_60V    (1U)
#define FEATURE_QS500_DYQH_LOW_USE_AUTO_RANGE (0U) /* 0=低电平固定档位，1=低电平启用ADC自动判档(预留) */
#define C_DYQH_LOW_DEFAULT_SET          (2U)       /* 低电平默认档位：0=48V,1=60V,2=72V */
#define GPIO_DYQH_PORT                  GPIOC
#define GPIO_DYQH_PIN                   GPIO_PIN_1
#define DYQH_ACTIVE_HIGH                (1U)
#define C_BAT_ADC_DIV                   (23U)   /* 分压比=(Rtop+Rbottom)/Rbottom */
#define C_BAT_ADC_CAL_DEN               (40600U)/* 电压校准分母：57.0V实测约显示56.5V，由40960微调 */
#define C_AUTO_VOL_RANGE                (1U)    /* 1=自动识别48/60/72V */
#define C_AUTO_VOL_48V_MAX              (5000U) /* 单位10mV */
#define C_AUTO_VOL_72V_MIN              (6200U) /* 单位10mV */
#define C_BAT_DEFAULT_SET               (1U)    /* 自动识别关闭时默认60V档 */
#define C_BAT_LEVEL_DEBOUNCE_COUNT      (30U)   /* 电量格缓变计数 */

/* 48V 电池阈值（单位 10mV），低到高对应 0~4 格分界。 */
#define C_BAT_48V_0                     (4300U)
#define C_BAT_48V_1                     (4450U)
#define C_BAT_48V_2                     (4550U)
#define C_BAT_48V_3                     (4700U)
#define C_BAT_48V_4                     (4850U)
/* 60V 电池阈值（单位 10mV），低到高对应 0~4 格分界。 */
#define C_BAT_60V_0                     (5300U)
#define C_BAT_60V_1                     (5450U)
#define C_BAT_60V_2                     (5650U)
#define C_BAT_60V_3                     (5900U)
#define C_BAT_60V_4                     (6050U)
/* 72V 电池阈值（单位 10mV），低到高对应 0~4 格分界。 */
#define C_BAT_72V_0                     (6400U)
#define C_BAT_72V_1                     (6650U)
#define C_BAT_72V_2                     (6850U)
#define C_BAT_72V_3                     (7050U)
#define C_BAT_72V_4                     (7250U)

/* --- 业务/APP配置 --- */
/* UI 上电/显示策略：控制自检时长、开机动画步进、SOC 快速段和保持时间。 */
#define UI_POWERON_SELFTEST_DURATION_MS  (1500U)
#define UI_SHOW_LIGHT_VOLTAGE            (0U)
#define UI_LIGHT_VOLTAGE_FILTER_ALPHA    (16U)
/* 开机阶段是否只做SOC动画（1=只做SOC，0=速度+SOC都做动画） */
#define UI_BOOT_SOC_ONLY                (1U)
#define UI_BOOT_SPEED_START             (25U)
#define UI_BOOT_SOC_START               (6U)
#define UI_BOOT_SPEED_STEP              (3U)
#define UI_BOOT_SPEED_STEP_TICKS        (3U)
#define UI_BOOT_SOC_STEP_TICKS          (8U)
#define UI_BOOT_SOC_FAST_TICKS          (2U)
#define UI_BOOT_SOC_FAST_DELTA          (3U)
#define UI_BOOT_SOC_FAST_STEP           (2U)
#define UI_BOOT_SOC_HOLD_MS             (1000U)
#define QS500_VOLTAGE_SET_PREVIEW_MS    (2000U) /* ODO 预览后显示电压档位时长 */
#define QS500_SOC_DIGIT_ENABLE          (0U)    /* 0=正常阶段关闭 SOC 百分比三位数码 */
/* QS500 速度显示诊断模式（临时调试）：
 * 0 = 关闭诊断，走正常业务显示；
 * 1 = 启用诊断。
 * 诊断子模式：
 * 0 = 速度区显示从 01 递增到 99 循环；
 * 1 = 速度区段位逐段点亮（先十位 A~G，再个位 A~G，再双 8）；
 * 2 = 图标/灯位逐项巡检（转向、大灯、示廓、故障、NFC、logo 等）。
 */
#define QS500_SPEED_DIAG_ENABLE         (0U)
#define QS500_SPEED_DIAG_MODE           (0U)
#define QS500_SPEED_DIAG_STEP_MS        (300U)
/* 电压显示调试：
 * 1 = 把电池电压显示到里程区，用于校准 ADC 电压；
 * 0 = 恢复正常 SOC/里程业务显示。
 */
#define QS500_VOLTAGE_DIGIT_TEST_ENABLE (0U)
/* NY8 帧调试显示：
 * 1 = 速度两位显示 frame_latest(0~63)，用于观察按键是否真正发码；
 * 0 = 速度区恢复正常速度显示。
 */
#define QS500_NY8_FRAME_DEBUG_ENABLE    (0U)
/* NY8 调试视图（显示在速度两位）：
 * 0=frame_latest(00~63)
 * 1=rx_state*10 + stable_cnt
 * 2=sync_low_ok_cnt
 * 3=sync_high_ok_cnt
 * 4=frame_ok_cnt
 * 5=bit_err_cnt
 * 6=last_low_ticks
 * 7=last_high_ticks
 * 8=pin_level(00/01)
 * 9=edge_cnt
 */
#define QS500_NY8_FRAME_DEBUG_VIEW      (0U)
/* NY8 调试显示更新周期（ms）：值越大，跳动越慢，便于肉眼观察。 */
#define QS500_NY8_FRAME_DEBUG_STEP_MS   (500U)
/* ODO 清零手势参数：
 * 条件：开机后保持速度=0，右转保持有效，累计大灯“灭->亮”沿达到目标次数后清零总/小计里程。
 */
#define QS500_ODO_RESET_HEADLIGHT_FLASH_TARGET (7U)
/* ODO 清零提示动画：显示位上的“8”每个相位保持时长（ms），共闪烁三次。 */
#define QS500_ODO_RESET_ANIM_PHASE_MS   (200U)
/* 联调开关：1=屏蔽 YXT 速度，固定按 0km/h 处理；0=恢复真实 YXT 速度。 */
#define QS500_ODO_RESET_FORCE_SPEED_ZERO_TEST (0U)
/* YXT 欠压位连续确认次数：连续收到该次数后，电量格按欠压优先级显示。 */
#define QS500_YXT_UV_CONFIRM_FRAMES     (3U)
/* 自动大灯阈值（单位 mV），当前 FEATURE_HEADLIGHT_CONTROL=0 时不会参与业务。 */
#define HEADLIGHT_ON_THRESHOLD_MV       (1500U)
#define HEADLIGHT_OFF_THRESHOLD_MV      (2100U)
#define HEADLIGHT_OFF_DELAY_MS          (5000U)

#endif
