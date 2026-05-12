#include "app_ui.h"
#include "app_nfc.h"
#include "app_work.h"
#include "yxt_proto.h"
#include "drv_ny8_lamp.h"
#include "drv_sm16306.h"
#include "bsp_gpio.h"
#include "bsp_adc.h"
#include "error_state.h"

/* --- 硬件 IO 映射 --- */
#define T_SEG_A  (1U << 8)
#define T_SEG_B  (1U << 9)
#define T_SEG_C  (1U << 10)
#define T_SEG_D  (1U << 11)
#define T_SEG_E  (1U << 12)
#define T_SEG_F  (1U << 13)
#define T_SEG_G  (1U << 14)

#define U_SEG_A  (1U << 0)
#define U_SEG_B  (1U << 1)
#define U_SEG_C  (1U << 2)
#define U_SEG_D  (1U << 3)
#define U_SEG_E  (1U << 4)
#define U_SEG_F  (1U << 5)
#define U_SEG_G  (1U << 6)

#define BATT_BAR1 ((1U << 13) | (1U << 14))
#define BATT_BAR2 ((1U << 11) | (1U << 12))
#define BATT_BAR3 ((1U << 9)  | (1U << 10))
#define BATT_BAR4 ((1U << 3)  | (1U << 6))
#define BATT_BAR5 ((1U << 2)  | (1U << 4))

#define ICON_OIL_CAN  (1U << 8)
#define ICON_KMH      (1U << 1)
#define ICON_HEADLIGHT (1U << 0)

#if defined(PROJECT_TARGET_QS500)
/* =========================
 * QS500 映射（原理图第5/6/7页）
 * ========================= */
#define QS500_GROUP_DA          0U
#define QS500_GROUP_DB          1U
#define QS500_GROUP_DC          2U

#define QS500_U4_OUT(n)         (1U << (n))
#define QS500_U2_OUT(n)         (1U << (n))
#define QS500_U7_OUT(n)         (1U << (n))

/* --- LED1（U4） --- */
#define QS500_DA_LEFT_TURN      QS500_U4_OUT(0)   /* 左转 */
#define QS500_DA_HEADLIGHT      QS500_U4_OUT(1)   /* 大灯 */
#define QS500_DA_READY_1        QS500_U4_OUT(2)   /* READY */
#define QS500_DA_READY_2        QS500_U4_OUT(3)   /* READY */
#define QS500_DA_MARKER_LIGHT   QS500_U4_OUT(4)   /* 示廓灯 */
#define QS500_DA_CRUISE         QS500_U4_OUT(5)   /* 巡航 */
#define QS500_DA_GEAR_ICON      QS500_U4_OUT(6)   /* 挡位 */
#define QS500_DA_RIGHT_TURN     QS500_U4_OUT(14)  /* 右转 */
#define QS500_DA_RESERVED_1     QS500_U4_OUT(15)  /* 预留1 */

/* 挡位8（单段）: a,b,c,d,e,f,g -> OUT1-7..13 */
#define QS500_G8_SEG_A          QS500_U4_OUT(7)
#define QS500_G8_SEG_B          QS500_U4_OUT(8)
#define QS500_G8_SEG_C          QS500_U4_OUT(9)
#define QS500_G8_SEG_D          QS500_U4_OUT(10)
#define QS500_G8_SEG_E          QS500_U4_OUT(11)
#define QS500_G8_SEG_F          QS500_U4_OUT(12)
#define QS500_G8_SEG_G          QS500_U4_OUT(13)

/* DB/DC 组：速度数码（双段并联）
 * a,b,c,d,e,f,g -> (0|1),(2|3),(4|5),(6|7),(8|9),(10|11),(12|13)
 */
#define QS500_SPD_SEG_A         (QS500_U4_OUT(0)  | QS500_U4_OUT(1))
#define QS500_SPD_SEG_B         (QS500_U4_OUT(2)  | QS500_U4_OUT(3))
#define QS500_SPD_SEG_C         (QS500_U4_OUT(4)  | QS500_U4_OUT(5))
#define QS500_SPD_SEG_D         (QS500_U4_OUT(6)  | QS500_U4_OUT(7))
#define QS500_SPD_SEG_E         (QS500_U4_OUT(8)  | QS500_U4_OUT(9))
#define QS500_SPD_SEG_F         (QS500_U4_OUT(10) | QS500_U4_OUT(11))
#define QS500_SPD_SEG_G         (QS500_U4_OUT(12) | QS500_U4_OUT(13))

#define QS500_DB_RESERVED_2     QS500_U4_OUT(14)  /* 预留2 */
#define QS500_DB_RESERVED_3     QS500_U4_OUT(15)  /* 预留3 */
#define QS500_DC_TCS            QS500_U4_OUT(14)  /* TCS */
#define QS500_DC_KMH            QS500_U4_OUT(15)  /* KM/H */
/* 第4页雾灯输入先映射到 LED1 预留2 位（后续可按实板调整） */
#define QS500_DB_FOG_LIGHT      QS500_DB_RESERVED_2

/* --- LED2（U2） --- */
#define QS500_DA_UV_ICON        QS500_U2_OUT(0)   /* 欠压灯 */
#define QS500_DA_SOC_LABEL      QS500_U2_OUT(15)  /* SOC 字样 */
#define QS500_DB_NFC_ICON       QS500_U2_OUT(14)  /* NFC */

/* 电量格1~5（从低到高） */
#define QS500_BATT_LV1          QS500_U2_OUT(7)   /* DA27 */
#define QS500_BATT_LV2          QS500_U2_OUT(11)  /* DA2B */
#define QS500_BATT_LV3          QS500_U2_OUT(15)  /* DB2F */
#define QS500_BATT_LV4          QS500_U2_OUT(3)   /* DB23 */
#define QS500_BATT_LV5          QS500_U2_OUT(7)   /* DB27 */

/* 电池框常亮边框（第6页） */
#define QS500_DA_BATT_FRAME_MASK (QS500_U2_OUT(1) | QS500_U2_OUT(2) | QS500_U2_OUT(3) | QS500_U2_OUT(4) | \
                                  QS500_U2_OUT(5) | QS500_U2_OUT(6) | QS500_U2_OUT(8) | QS500_U2_OUT(9) | \
                                  QS500_U2_OUT(10) | QS500_U2_OUT(12) | QS500_U2_OUT(13) | QS500_U2_OUT(14))
#define QS500_DB_BATT_FRAME_MASK (QS500_U2_OUT(4) | QS500_U2_OUT(5) | QS500_U2_OUT(6) | QS500_U2_OUT(8) | \
                                  QS500_U2_OUT(9) | QS500_U2_OUT(10) | QS500_U2_OUT(11) | QS500_U2_OUT(12) | \
                                  QS500_U2_OUT(13))

/* --- LED3（U7） --- */
#define QS500_DB_KM_ICON        QS500_U7_OUT(11)  /* KM */
#define QS500_DC_MOTOR_FAULT    QS500_U7_OUT(0)   /* 电机故障 */
#define QS500_DC_CTRL_FAULT     QS500_U7_OUT(1)   /* 控制器故障 */
#define QS500_DC_BRAKE_FAULT    QS500_U7_OUT(2)   /* 刹车故障 */
#define QS500_DC_THROTTLE_FAULT QS500_U7_OUT(3)   /* 转把故障 */
#define QS500_DC_LOGO_MASK      (QS500_U7_OUT(4) | QS500_U7_OUT(5) | QS500_U7_OUT(6) | \
                                 QS500_U7_OUT(7) | QS500_U7_OUT(8) | QS500_U7_OUT(9))

static const uint16_t QS500_SPD_DIGIT_MASK[10] = {
    QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_C | QS500_SPD_SEG_D | QS500_SPD_SEG_E | QS500_SPD_SEG_F,
    QS500_SPD_SEG_B | QS500_SPD_SEG_C,
    QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_G | QS500_SPD_SEG_E | QS500_SPD_SEG_D,
    QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_G | QS500_SPD_SEG_C | QS500_SPD_SEG_D,
    QS500_SPD_SEG_F | QS500_SPD_SEG_G | QS500_SPD_SEG_B | QS500_SPD_SEG_C,
    QS500_SPD_SEG_A | QS500_SPD_SEG_F | QS500_SPD_SEG_G | QS500_SPD_SEG_C | QS500_SPD_SEG_D,
    QS500_SPD_SEG_A | QS500_SPD_SEG_F | QS500_SPD_SEG_E | QS500_SPD_SEG_D | QS500_SPD_SEG_C | QS500_SPD_SEG_G,
    QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_C,
    QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_C | QS500_SPD_SEG_D | QS500_SPD_SEG_E | QS500_SPD_SEG_F | QS500_SPD_SEG_G,
    QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_C | QS500_SPD_SEG_D | QS500_SPD_SEG_F | QS500_SPD_SEG_G
};

static const uint16_t QS500_GEAR_DIGIT_MASK[10] = {
    QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_C | QS500_G8_SEG_D | QS500_G8_SEG_E | QS500_G8_SEG_F,
    QS500_G8_SEG_B | QS500_G8_SEG_C,
    QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_G | QS500_G8_SEG_E | QS500_G8_SEG_D,
    QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_G | QS500_G8_SEG_C | QS500_G8_SEG_D,
    QS500_G8_SEG_F | QS500_G8_SEG_G | QS500_G8_SEG_B | QS500_G8_SEG_C,
    QS500_G8_SEG_A | QS500_G8_SEG_F | QS500_G8_SEG_G | QS500_G8_SEG_C | QS500_G8_SEG_D,
    QS500_G8_SEG_A | QS500_G8_SEG_F | QS500_G8_SEG_E | QS500_G8_SEG_D | QS500_G8_SEG_C | QS500_G8_SEG_G,
    QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_C,
    QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_C | QS500_G8_SEG_D | QS500_G8_SEG_E | QS500_G8_SEG_F | QS500_G8_SEG_G,
    QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_C | QS500_G8_SEG_D | QS500_G8_SEG_F | QS500_G8_SEG_G
};
#endif

#ifndef UI_POWERON_SELFTEST_DURATION_MS
#define UI_POWERON_SELFTEST_DURATION_MS 1500U
#endif
#define UI_SELFTEST_DIGIT_MASK (T_SEG_A | T_SEG_B | T_SEG_C | T_SEG_D | T_SEG_E | T_SEG_F | T_SEG_G | \
                                U_SEG_A | U_SEG_B | U_SEG_C | U_SEG_D | U_SEG_E | U_SEG_F | U_SEG_G)
#define UI_SELFTEST_ICON_MASK  (ICON_OIL_CAN | ICON_KMH | ICON_HEADLIGHT | \
                                BATT_BAR1 | BATT_BAR2 | BATT_BAR3 | BATT_BAR4 | BATT_BAR5)
#define UI_ERR_E_TENS_MASK      (T_SEG_A | T_SEG_F | T_SEG_G | T_SEG_E | T_SEG_D)
#define UI_ERR_1_UNITS_MASK     (U_SEG_B | U_SEG_C)
#define UI_ERR_E1_MASK          (UI_ERR_E_TENS_MASK | UI_ERR_1_UNITS_MASK)

#ifndef UI_SHOW_LIGHT_VOLTAGE
#define UI_SHOW_LIGHT_VOLTAGE  0U
#endif
#ifndef UI_LIGHT_VOLTAGE_FILTER_ALPHA
#define UI_LIGHT_VOLTAGE_FILTER_ALPHA  16U
#endif

#ifndef HEADLIGHT_ON_THRESHOLD_MV
#define HEADLIGHT_ON_THRESHOLD_MV   1500U
#endif
#ifndef HEADLIGHT_OFF_THRESHOLD_MV
#define HEADLIGHT_OFF_THRESHOLD_MV  2100U
#endif
#ifndef HEADLIGHT_OFF_DELAY_MS
#define HEADLIGHT_OFF_DELAY_MS      5000U
#endif
#ifndef UI_TURN_BLINK_ON_MS
#define UI_TURN_BLINK_ON_MS         500U
#endif
#ifndef UI_TURN_BLINK_OFF_MS
#define UI_TURN_BLINK_OFF_MS        700U
#endif

#ifndef UI_BOOT_SPEED_START
#define UI_BOOT_SPEED_START      25U
#endif
#ifndef UI_BOOT_SOC_START
#define UI_BOOT_SOC_START        6U
#endif
#ifndef UI_BOOT_SPEED_STEP
#define UI_BOOT_SPEED_STEP       3U
#endif
#ifndef UI_BOOT_SPEED_STEP_TICKS
#define UI_BOOT_SPEED_STEP_TICKS 3U
#endif
#ifndef UI_BOOT_SOC_STEP_TICKS
#define UI_BOOT_SOC_STEP_TICKS   8U
#endif
#ifndef UI_BOOT_SOC_FAST_TICKS
#define UI_BOOT_SOC_FAST_TICKS   2U
#endif
#ifndef UI_BOOT_SOC_FAST_DELTA
#define UI_BOOT_SOC_FAST_DELTA   3U
#endif
#ifndef UI_BOOT_SOC_FAST_STEP
#define UI_BOOT_SOC_FAST_STEP    2U
#endif
#ifndef UI_BOOT_SOC_HOLD_MS
#define UI_BOOT_SOC_HOLD_MS      1000U
#endif

#ifndef UI_BOOT_SOC_ONLY
#define UI_BOOT_SOC_ONLY         1U
#endif

#ifndef FEATURE_QS500_SOC_FROM_ADC
#define FEATURE_QS500_SOC_FROM_ADC 0U
#endif

/* g_yxt_data.soc 映射后的显示状态：
 * 0: SOC < 10%，第一格 + 油壶灯闪烁
 * 1: 10% <= SOC < 15%，第一格 + 油壶灯常亮
 * 2: 15% <= SOC <= 20%，第一格常亮
 * 3: 20% < SOC <= 40%，两格常亮
 * 4: 40% < SOC <= 60%，三格常亮
 * 5: 60% < SOC <= 80%，四格常亮
 * 6: SOC > 80%，五格常亮
 */
#define UI_SOC_LT10_BLINK          0U
#define UI_SOC_10_14_OIL_ON        1U
#define UI_SOC_15_20_ONE_BAR       2U
#define UI_SOC_21_40_TWO_BAR       3U
#define UI_SOC_41_60_THREE_BAR     4U
#define UI_SOC_61_80_FOUR_BAR      5U
#define UI_SOC_GT80_FIVE_BAR       6U
#define UI_SOC_MAX_LEVEL           UI_SOC_GT80_FIVE_BAR

#if !defined(PROJECT_TARGET_QS500)
static const uint16_t TENS_DIGIT_TABLE[] = {
    T_SEG_A | T_SEG_B | T_SEG_C | T_SEG_D | T_SEG_E | T_SEG_F,
    T_SEG_B | T_SEG_C,
    T_SEG_A | T_SEG_B | T_SEG_G | T_SEG_E | T_SEG_D,
    T_SEG_A | T_SEG_B | T_SEG_G | T_SEG_C | T_SEG_D,
    T_SEG_F | T_SEG_G | T_SEG_B | T_SEG_C,
    T_SEG_A | T_SEG_F | T_SEG_G | T_SEG_C | T_SEG_D,
    T_SEG_A | T_SEG_F | T_SEG_E | T_SEG_D | T_SEG_C | T_SEG_G,
    T_SEG_A | T_SEG_B | T_SEG_C,
    T_SEG_A | T_SEG_B | T_SEG_C | T_SEG_D | T_SEG_E | T_SEG_F | T_SEG_G,
    T_SEG_A | T_SEG_B | T_SEG_C | T_SEG_D | T_SEG_F | T_SEG_G
};

static const uint16_t UNITS_DIGIT_TABLE[] = {
    U_SEG_A | U_SEG_B | U_SEG_C | U_SEG_D | U_SEG_E | U_SEG_F,
    U_SEG_B | U_SEG_C,
    U_SEG_A | U_SEG_B | U_SEG_G | U_SEG_E | U_SEG_D,
    U_SEG_A | U_SEG_B | U_SEG_G | U_SEG_C | U_SEG_D,
    U_SEG_F | U_SEG_G | U_SEG_B | U_SEG_C,
    U_SEG_A | U_SEG_F | U_SEG_G | U_SEG_C | U_SEG_D,
    U_SEG_A | U_SEG_F | U_SEG_E | U_SEG_D | U_SEG_C | U_SEG_G,
    U_SEG_A | U_SEG_B | U_SEG_C,
    U_SEG_A | U_SEG_B | U_SEG_C | U_SEG_D | U_SEG_E | U_SEG_F | U_SEG_G,
    U_SEG_A | U_SEG_B | U_SEG_C | U_SEG_D | U_SEG_F | U_SEG_G
};
#endif

#if !defined(PROJECT_TARGET_QS500)
static uint16_t g_display_buffer[NUM_SCAN_GROUPS];// 显示缓存
#endif
#if defined(PROJECT_TARGET_QS500)
/* QS500 使用 “扫描组 x 芯片(U4/U2/U7)” 的三平面缓存 */
static uint16_t g_qs500_scan_u4[NUM_SCAN_GROUPS];
static uint16_t g_qs500_scan_u2[NUM_SCAN_GROUPS];
static uint16_t g_qs500_scan_u7[NUM_SCAN_GROUPS];
#endif
static bool s_ui_is_inited = false;
static bool s_is_lamp_on = false; // 记录大灯当前状态
#if (FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
static bool s_is_lamp_off_pending = false;
static uint32_t s_lamp_off_start_ms = 0;
#endif
static bool s_poweron_selftest_active = false;
static uint32_t s_poweron_selftest_start_ms = 0;
static bool s_boot_display_active = false;
static uint8_t s_boot_speed_display = UI_BOOT_SPEED_START;
static uint8_t s_boot_soc_display = UI_BOOT_SOC_START;
#if !UI_BOOT_SOC_ONLY
static uint8_t s_boot_speed_tick = 0;
#endif
static uint8_t s_boot_soc_tick = 0;
static uint32_t s_boot_soc_hold_start_ms = 0;
#if defined(PROJECT_TARGET_QS500)
static bool s_turn_blink_on = true;
static uint32_t s_turn_blink_last_ms = 0;
#endif
extern volatile uint32_t sys_tick_1ms;

void App_UI_EnterBootDisplay(void) {
    s_boot_display_active = true;
    s_boot_speed_display = UI_BOOT_SPEED_START;
    s_boot_soc_display = UI_BOOT_SOC_START;
#if !UI_BOOT_SOC_ONLY
    s_boot_speed_tick = 0;
#endif
    s_boot_soc_tick = 0;
#if defined(PROJECT_TARGET_QS500)
    s_turn_blink_on = true;
    s_turn_blink_last_ms = sys_tick_1ms;
#endif
}

void App_UI_EnterSelfTest(void) {
    s_poweron_selftest_active = true;
    s_poweron_selftest_start_ms = sys_tick_1ms;
    s_boot_display_active = false;
}

void App_UI_Init(void) {
    if (s_ui_is_inited) return; // 避免重复初始化

    /* 1. 硬件驱动层配置 */

#if defined(PROJECT_TARGET_QS500)
    Drv_SM16306_WriteChain3(0x0000U, 0x0000U, 0x0000U); // 级联三片统一清零
#else
    Drv_SM16306_Write(0x0000);         // 初始清零
#endif
    Drv_SM16306_DisplayControl(true);  // 开启显示控制

    /* 2. 应用业务层配置 */
    for(int i = 0; i < NUM_SCAN_GROUPS; i++) {
#if !defined(PROJECT_TARGET_QS500)
        g_display_buffer[i] = 0;       // 清空显示缓存
#endif
#if defined(PROJECT_TARGET_QS500)
        g_qs500_scan_u4[i] = 0U;
        g_qs500_scan_u2[i] = 0U;
        g_qs500_scan_u7[i] = 0U;
#endif
    }

    // 默认上电先走 1.5s 全灯自检，开机动画逻辑保留但不自动触发
    s_poweron_selftest_active = true;
    s_poweron_selftest_start_ms = sys_tick_1ms;
    s_boot_display_active = false;
#if defined(PROJECT_TARGET_QS500)
    s_turn_blink_on = true;
    s_turn_blink_last_ms = sys_tick_1ms;
#endif
#if defined(PROJECT_TARGET_QS500)
    /* QS500 起板阶段：自检先全亮，便于快速确认灯板链路 */
    g_qs500_scan_u4[QS500_GROUP_DA] = 0xFFFFU;
    g_qs500_scan_u4[QS500_GROUP_DB] = 0xFFFFU;
    g_qs500_scan_u4[QS500_GROUP_DC] = 0xFFFFU;
    g_qs500_scan_u2[QS500_GROUP_DA] = 0xFFFFU;
    g_qs500_scan_u2[QS500_GROUP_DB] = 0xFFFFU;
    g_qs500_scan_u2[QS500_GROUP_DC] = 0xFFFFU;
    g_qs500_scan_u7[QS500_GROUP_DA] = 0xFFFFU;
    g_qs500_scan_u7[QS500_GROUP_DB] = 0xFFFFU;
    g_qs500_scan_u7[QS500_GROUP_DC] = 0xFFFFU;
#else
    g_display_buffer[0] = UI_SELFTEST_DIGIT_MASK;
    g_display_buffer[1] = UI_SELFTEST_DIGIT_MASK;
    g_display_buffer[2] = UI_SELFTEST_ICON_MASK;
#endif
    s_ui_is_inited = true;             // 标记已完成初始化
}

/**
 * @brief 测试版逻辑任务：自动变动数字并闪烁图标
 * @note 假设调度器频率为 100ms
 */
void App_UI_Logic_Task(void) {
    // 1. 防御性懒初始化
    if (!s_ui_is_inited) {
        App_UI_Init();
        return;
    }

    if (s_poweron_selftest_active) {
        if ((sys_tick_1ms - s_poweron_selftest_start_ms) < UI_POWERON_SELFTEST_DURATION_MS) {
#if defined(PROJECT_TARGET_QS500)
            g_qs500_scan_u4[QS500_GROUP_DA] = 0xFFFFU;
            g_qs500_scan_u4[QS500_GROUP_DB] = 0xFFFFU;
            g_qs500_scan_u4[QS500_GROUP_DC] = 0xFFFFU;
            g_qs500_scan_u2[QS500_GROUP_DA] = 0xFFFFU;
            g_qs500_scan_u2[QS500_GROUP_DB] = 0xFFFFU;
            g_qs500_scan_u2[QS500_GROUP_DC] = 0xFFFFU;
            g_qs500_scan_u7[QS500_GROUP_DA] = 0xFFFFU;
            g_qs500_scan_u7[QS500_GROUP_DB] = 0xFFFFU;
            g_qs500_scan_u7[QS500_GROUP_DC] = 0xFFFFU;
#else
            g_display_buffer[0] = UI_SELFTEST_DIGIT_MASK;
            g_display_buffer[1] = UI_SELFTEST_DIGIT_MASK;
            g_display_buffer[2] = UI_SELFTEST_ICON_MASK;
#endif
            return;
        }
        s_poweron_selftest_active = false;

        // 自检结束后：直接切入真实值显示
        s_boot_display_active = false;
    }

    switch (g_dash_error_state) {
        case DASH_ERR_E1_YXT_OFFLINE:
#if defined(PROJECT_TARGET_QS500)
            g_qs500_scan_u4[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u4[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u4[QS500_GROUP_DC] = QS500_DC_KMH;
            g_qs500_scan_u2[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u2[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u2[QS500_GROUP_DC] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DC] = 0U;
            return;
#else
            g_display_buffer[0] = UI_ERR_E1_MASK;
            g_display_buffer[1] = UI_ERR_E1_MASK;
            g_display_buffer[2] = 0;
            return;
#endif
        case DASH_ERR_NONE:
        default:
            break;
    }

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NFC_WS1850
    {
        App_Work_Mode_t work_mode = App_Work_GetMode();
        static uint8_t s_learn_blink_cnt = 0U;

        if (work_mode == APP_WORK_MODE_OFF) {
            g_qs500_scan_u4[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u4[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u4[QS500_GROUP_DC] = 0U;
            g_qs500_scan_u2[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u2[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u2[QS500_GROUP_DC] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DC] = 0U;
            return;
        }

        if (work_mode == APP_WORK_MODE_LEARN_CARD) {
            uint16_t u4_da = (uint16_t)(QS500_DA_READY_1 | QS500_DA_READY_2);
            uint16_t u2_da = QS500_DA_SOC_LABEL;
            uint16_t u2_db = 0U;

            s_learn_blink_cnt++;
            if ((s_learn_blink_cnt % 20U) < 10U) {
                u2_db |= QS500_DB_NFC_ICON;
            }

            g_qs500_scan_u4[QS500_GROUP_DA] = u4_da;
            g_qs500_scan_u4[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u4[QS500_GROUP_DC] = 0U;
            g_qs500_scan_u2[QS500_GROUP_DA] = u2_da;
            g_qs500_scan_u2[QS500_GROUP_DB] = u2_db;
            g_qs500_scan_u2[QS500_GROUP_DC] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DC] = 0U;
            return;
        }
    }
#endif

    uint8_t target_speed = g_yxt_data.speed;
    uint8_t display_soc = g_yxt_data.soc;

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    display_soc = bsp_adc_get_qs500_soc_state();
#endif

    if (target_speed > 99U) target_speed = 99U;
    if (display_soc > UI_SOC_MAX_LEVEL) display_soc = UI_SOC_MAX_LEVEL;

    if (s_boot_display_active) {
#if UI_BOOT_SOC_ONLY
        s_boot_speed_display = target_speed;
#else
        if (s_boot_speed_display > target_speed) {
            s_boot_speed_tick++;
            if (s_boot_speed_tick >= UI_BOOT_SPEED_STEP_TICKS) {
                uint8_t speed_delta = s_boot_speed_display - target_speed;
                s_boot_speed_display -= (speed_delta > UI_BOOT_SPEED_STEP) ? UI_BOOT_SPEED_STEP : speed_delta;
                s_boot_speed_tick = 0;
            }
        } else if (s_boot_speed_display < target_speed) {
            s_boot_speed_display = target_speed;
            s_boot_speed_tick = 0;
        }
#endif

        if ((sys_tick_1ms - s_boot_soc_hold_start_ms) < UI_BOOT_SOC_HOLD_MS) {
            s_boot_soc_display = UI_SOC_MAX_LEVEL;
            s_boot_soc_tick = 0U;
        } else if (s_boot_soc_display > display_soc) {
            s_boot_soc_tick++;
            uint8_t soc_delta = s_boot_soc_display - display_soc;
            uint8_t soc_step = 1U;
            uint8_t soc_step_ticks = UI_BOOT_SOC_STEP_TICKS;

            if (soc_delta >= UI_BOOT_SOC_FAST_DELTA) {
                soc_step = UI_BOOT_SOC_FAST_STEP;
                soc_step_ticks = UI_BOOT_SOC_FAST_TICKS;
            }

            if (s_boot_soc_tick >= soc_step_ticks) {
                s_boot_soc_display -= (soc_delta > soc_step) ? soc_step : soc_delta;
                s_boot_soc_tick = 0;
            }
        } else {
            s_boot_soc_display = display_soc;
            s_boot_soc_tick = 0;
        }

        if ((s_boot_speed_display == target_speed) && (s_boot_soc_display == display_soc)) {
            s_boot_display_active = false;
        }
    }

    uint8_t current_speed = s_boot_display_active ? s_boot_speed_display : target_speed;
    uint8_t current_soc = s_boot_display_active ? s_boot_soc_display : display_soc;

#if defined(PROJECT_TARGET_QS500)
    /* QS500:
     * 按扫描组分别构建 U4/U2/U7 三片数据。
     */
    static uint8_t ui_blink_cnt = 0U;
    ui_blink_cnt++;

    uint8_t speed = current_speed;
    uint8_t speed_tens = speed / 10U;
    uint8_t speed_ones = speed % 10U;
    uint16_t u4_da = 0U, u4_db = 0U, u4_dc = 0U;
    uint16_t u2_da = 0U, u2_db = 0U, u2_dc = 0U;
    uint16_t u7_da = 0U, u7_db = 0U, u7_dc = 0U;

    (void)u2_dc;
    (void)u7_da;

    /* READY：在线时常亮两颗 */
    if (g_yxt_data.is_online) {
        u4_da |= (QS500_DA_READY_1 | QS500_DA_READY_2);
    }

    /* NY8 灯测状态（左/右转、示廓、雾灯、大灯） */
    if (g_ny8_lamp_data.valid) {
        bool has_turn_cmd = (g_ny8_lamp_data.left_turn || g_ny8_lamp_data.right_turn);
        bool turn_visible = true;
        s_is_lamp_on = g_ny8_lamp_data.headlight;

        if (has_turn_cmd) {
            uint32_t now_ms = sys_tick_1ms;
            uint32_t phase_ms = s_turn_blink_on ? UI_TURN_BLINK_ON_MS : UI_TURN_BLINK_OFF_MS;
            if ((now_ms - s_turn_blink_last_ms) >= phase_ms) {
                s_turn_blink_on = !s_turn_blink_on;
                s_turn_blink_last_ms = now_ms;
            }
            turn_visible = s_turn_blink_on;
        } else {
            s_turn_blink_on = true;
            s_turn_blink_last_ms = sys_tick_1ms;
        }

        if (g_ny8_lamp_data.left_turn && turn_visible) {
            u4_da |= QS500_DA_LEFT_TURN;
        }
        if (g_ny8_lamp_data.right_turn && turn_visible) {
            u4_da |= QS500_DA_RIGHT_TURN;
        }
        if (g_ny8_lamp_data.marker_light) {
            u4_da |= QS500_DA_MARKER_LIGHT;
        }
        if (g_ny8_lamp_data.fog_light) {
            u4_db |= QS500_DB_FOG_LIGHT;
        }
    } else {
        s_is_lamp_on = false;
        s_turn_blink_on = true;
        s_turn_blink_last_ms = sys_tick_1ms;
    }

    /* 大灯图标 */
    if (s_is_lamp_on) {
        u4_da |= QS500_DA_HEADLIGHT;
    }

    /* 巡航图标（协议状态位） */
    if (g_yxt_data.is_cruise) {
        u4_da |= QS500_DA_CRUISE;
    }

    /* 挡位图标与挡位8数字 */
    uint8_t gear = g_yxt_data.gear;
    if (gear > 9U) gear = 9U;
    if (gear >= 1U) {
        u4_da |= QS500_DA_GEAR_ICON;
        u4_da |= QS500_GEAR_DIGIT_MASK[gear];
    }

    u4_db |= QS500_SPD_DIGIT_MASK[speed_tens];
    u4_dc |= QS500_SPD_DIGIT_MASK[speed_ones];

    /* LED1 页固定功能位 */
    u4_dc |= QS500_DC_KMH; // 速度单位常亮

    /* 欠压灯 */
    if (g_yxt_data.is_under_vol) {
        u2_da |= QS500_DA_UV_ICON;
    }

    /* LED2 电池框 + SOC 字样 */
    u2_da |= QS500_DA_BATT_FRAME_MASK;
    u2_db |= QS500_DB_BATT_FRAME_MASK;
    u2_da |= QS500_DA_SOC_LABEL;

    /* 电量格 1~5 */
    switch (current_soc) {
        case UI_SOC_GT80_FIVE_BAR:
            u2_db |= QS500_BATT_LV5;
        case UI_SOC_61_80_FOUR_BAR:
            u2_db |= QS500_BATT_LV4;
        case UI_SOC_41_60_THREE_BAR:
            u2_db |= QS500_BATT_LV3;
        case UI_SOC_21_40_TWO_BAR:
            u2_da |= QS500_BATT_LV2;
        case UI_SOC_15_20_ONE_BAR:
        case UI_SOC_10_14_OIL_ON:
            u2_da |= QS500_BATT_LV1;
            break;
        case UI_SOC_LT10_BLINK:
        default:
            if ((ui_blink_cnt % 20U) < 10U) {
                u2_da |= QS500_BATT_LV1;
            }
            break;
    }

    /* NFC 指示：使用真实 NFC 匹配状态 */
#if FEATURE_QS500_NFC_WS1850
    if (App_NFC_IsCardMatched()) {
        u2_db |= QS500_DB_NFC_ICON;
    }
#else
    if (g_yxt_data.is_parking) {
        u2_db |= QS500_DB_NFC_ICON;
    }
#endif

    /* LED3: KM 与故障灯 */
    u7_db |= QS500_DB_KM_ICON;
    if (g_yxt_data.is_motor_fault) {
        u7_dc |= QS500_DC_MOTOR_FAULT;
    }
    if (g_yxt_data.is_controller_fault) {
        u7_dc |= QS500_DC_CTRL_FAULT;
    }
    if (g_yxt_data.is_brake) {
        u7_dc |= QS500_DC_BRAKE_FAULT;
    }
    if (g_yxt_data.is_throttle_fault) {
        u7_dc |= QS500_DC_THROTTLE_FAULT;
    }

    g_qs500_scan_u4[QS500_GROUP_DA] = u4_da;
    g_qs500_scan_u4[QS500_GROUP_DB] = u4_db;
    g_qs500_scan_u4[QS500_GROUP_DC] = u4_dc;
    g_qs500_scan_u2[QS500_GROUP_DA] = u2_da;
    g_qs500_scan_u2[QS500_GROUP_DB] = u2_db;
    g_qs500_scan_u2[QS500_GROUP_DC] = u2_dc;
    g_qs500_scan_u7[QS500_GROUP_DA] = u7_da;
    g_qs500_scan_u7[QS500_GROUP_DB] = u7_db;
    g_qs500_scan_u7[QS500_GROUP_DC] = u7_dc;
    return;
#else
#if UI_SHOW_LIGHT_VOLTAGE
    static uint32_t s_ui_light_voltage_filtered = 0;
    uint32_t v_light = bsp_adc_get_filtered_voltage();

    if (s_ui_light_voltage_filtered == 0U) {
        s_ui_light_voltage_filtered = v_light;
    } else {
        s_ui_light_voltage_filtered =
            (v_light + s_ui_light_voltage_filtered * (UI_LIGHT_VOLTAGE_FILTER_ALPHA - 1U)) /
            UI_LIGHT_VOLTAGE_FILTER_ALPHA;
    }

    uint32_t voltage_display = s_ui_light_voltage_filtered / 100U;
    if (voltage_display > 99U) voltage_display = 99U;

    uint16_t tens_mask = TENS_DIGIT_TABLE[voltage_display / 10U];
    uint16_t units_mask = UNITS_DIGIT_TABLE[voltage_display % 10U];
#else
    uint16_t tens_mask = TENS_DIGIT_TABLE[current_speed / 10];
    uint16_t units_mask = UNITS_DIGIT_TABLE[current_speed % 10];
#endif

    // 4. 将位图写入显示缓存
    // 根据你的硬件定义，g_display_buffer[0] 和 [1] 负责数字显示
    g_display_buffer[0] = tens_mask | units_mask;
    g_display_buffer[1] = tens_mask | units_mask;

    /* --- 第二部分：电量与图标显示 (DC 组) --- */
    uint16_t icon_buffer = ICON_KMH; // 默认 KM/H 单位图标常亮
    
    // 使用静态变量作为简单的闪烁计时器 (假设任务周期 50ms，10 次为 500ms)
    static uint8_t ui_blink_cnt = 0;
    ui_blink_cnt++;

    // 根据动画后的 SOC 显示状态点亮电量格
    // 注意：UI_SOC_LT10_BLINK 状态下，第一格也要跟油壶灯一起闪烁，所以这里先不常亮第一格。
    switch (current_soc) {
        case UI_SOC_GT80_FIVE_BAR:
            icon_buffer |= BATT_BAR5;
        case UI_SOC_61_80_FOUR_BAR:
            icon_buffer |= BATT_BAR4;
        case UI_SOC_41_60_THREE_BAR:
            icon_buffer |= BATT_BAR3;
        case UI_SOC_21_40_TWO_BAR:
            icon_buffer |= BATT_BAR2;
        case UI_SOC_15_20_ONE_BAR:
        case UI_SOC_10_14_OIL_ON:
            icon_buffer |= BATT_BAR1;
            break;

        case UI_SOC_LT10_BLINK:
        default:
            break;
    }

    // 开机动画结束后，再按真实 SOC 显示油壶灯/低电闪烁
    if (!s_boot_display_active) {
        if (display_soc == UI_SOC_10_14_OIL_ON) {
            icon_buffer |= ICON_OIL_CAN;
        } else if ((display_soc == UI_SOC_LT10_BLINK) && ((ui_blink_cnt % 20U) < 10U)) {
            icon_buffer |= (BATT_BAR1 | ICON_OIL_CAN);
        }
    }

    // P 档图标逻辑 (如果 g_yxt_data.is_parking 为真)
    if (g_yxt_data.is_parking) {
        // 假设你有一个 P 档图标宏，可以加在这里
        // icon_buffer |= ICON_PARKING; 
    }

    if (s_is_lamp_on) {
        icon_buffer |= ICON_HEADLIGHT;
    }

    // 将最终生成的图标位图存入 DC 扫描组
    g_display_buffer[2] = icon_buffer;
#endif
}

/**
 * @brief 物理扫描刷新 (由调度器 4ms 调用一次)
 */
void Task_DisplayUpdate(void) {
    // 关键防御：如果显示系统未就绪，强制消隐并退出
    if (!s_ui_is_inited) {
        App_UI_Init();
#if FEATURE_GPIO_SCAN
        std_gpio_set_pin(GPIO_SCAN_PORT, GPIO_SCAN_A_PIN | GPIO_SCAN_B_PIN | GPIO_SCAN_C_PIN);
#endif
        return;
    }

#if FEATURE_GPIO_SCAN
    static uint8_t idx = 0;
    // 1. 消隐 
    std_gpio_set_pin(GPIO_SCAN_PORT, GPIO_SCAN_A_PIN | GPIO_SCAN_B_PIN | GPIO_SCAN_C_PIN);
    // 2. 数据下发 [cite: 1]
    Drv_SM16306_Write(g_display_buffer[idx]);
    // 3. 选通对应 COM 组
    switch(idx) {
        case 0: std_gpio_reset_pin(GPIO_SCAN_PORT, GPIO_SCAN_A_PIN); break;
        case 1: std_gpio_reset_pin(GPIO_SCAN_PORT, GPIO_SCAN_B_PIN); break;
        case 2: std_gpio_reset_pin(GPIO_SCAN_PORT, GPIO_SCAN_C_PIN); break;
    }
    if (++idx >= NUM_SCAN_GROUPS) idx = 0;
#else
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SM_SCAN
    /* 非扫描模式（QS500 起步阶段）:
     * 不操作 GPIO 扫描口，改为通过 U7 的 OUT3-13/14/15 进行组选通。
     */
    static uint8_t idx = 0;
    uint16_t scan_sel;
    switch (idx) {
        case 0: scan_sel = QS500_SCAN_SEL_DA; break;
        case 1: scan_sel = QS500_SCAN_SEL_DB; break;
        default: scan_sel = QS500_SCAN_SEL_DC; break;
    }

    uint16_t u4_data = g_qs500_scan_u4[idx];
    uint16_t u2_data = g_qs500_scan_u2[idx];
    /* U7 基础数据（不含 DA/DB/DC 组选通信号） */
    uint16_t u7_base = (uint16_t)(g_qs500_scan_u7[idx] & (uint16_t)(~QS500_SCAN_SEL_MASK));

#if FEATURE_QS500_SCAN_BLANKING
    /* 先发送全组关闭帧，消除切组残影 */
    Drv_SM16306_WriteChain3(u4_data, u2_data, u7_base);
#endif

    /* 再发送目标组选通帧 */
    uint16_t u7_data = (uint16_t)(u7_base | scan_sel);
    Drv_SM16306_WriteChain3(u4_data, u2_data, u7_data);

    if (++idx >= NUM_SCAN_GROUPS) idx = 0;
#else
    Drv_SM16306_Write(g_display_buffer[0]);
#endif
#endif
}

/**
 * @brief 自动大灯逻辑任务
 * @note 建议调度周期：50ms - 100ms
 */
void App_Headlight_Control_Task(void) {
#if !(FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NY8_LAMP
    /* QS500：大灯来源改为 NY8 DAT，上层不再从 ADC 链路改写该状态 */
    return;
#else
    if (s_is_lamp_on) {
        std_gpio_reset_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN);
        s_is_lamp_on = false;
#if !defined(PROJECT_TARGET_QS500)
        g_display_buffer[2] &= (uint16_t)(~ICON_HEADLIGHT);
#endif
    }
    return;
#endif
#else
    uint32_t v_light = bsp_adc_get_filtered_voltage(); // 获取滤波后的电压 (mV)
    uint32_t current_time = sys_tick_1ms;

    if (!s_is_lamp_on) {
        // 如果灯是关的，电压低于 1.4V (1400) 则开灯
        if (v_light < HEADLIGHT_ON_THRESHOLD_MV) {
            std_gpio_set_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN); // 高电平开大灯
            s_is_lamp_on = true;
            s_is_lamp_off_pending = false;
#if !defined(PROJECT_TARGET_QS500)
            g_display_buffer[2] |= ICON_HEADLIGHT;
#endif
        }
    } 
    else {
        // 如果灯是开的，电压高于 2V (2000mV) 持续 5 秒才关灯
        if (v_light > HEADLIGHT_OFF_THRESHOLD_MV) {
            if (!s_is_lamp_off_pending) {
                s_lamp_off_start_ms = current_time;
                s_is_lamp_off_pending = true;
            } else if ((current_time - s_lamp_off_start_ms) >= HEADLIGHT_OFF_DELAY_MS) {
                std_gpio_reset_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN); // 低电平关大灯
                s_is_lamp_on = false;
                s_is_lamp_off_pending = false;
#if !defined(PROJECT_TARGET_QS500)
                g_display_buffer[2] &= (uint16_t)(~ICON_HEADLIGHT);
#endif
            }
        } else {
            s_is_lamp_off_pending = false;
        }
    }
#endif
}
