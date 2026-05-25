/**
 * @file app_ui.c
 * @brief 应用层 UI 显示与灯光控制逻辑。
 * @note 本文件负责把一线通、NFC、NY8 灯测、ADC、电源/错误状态等业务数据转换为
 *       SM16306 可直接输出的显示位图。低频任务负责“算显示内容”，高频任务负责
 *       “物理扫描刷新”，两者通过显示缓存解耦。
 */
#include "app_ui.h"
#include "app_nfc.h"
#include "app_odo.h"
#include "app_work.h"
#include "yxt_proto.h"
#include "drv_ny8_lamp.h"
#include "drv_sm16306.h"
#include "bsp_gpio.h"
#include "bsp_adc.h"
#include "error_state.h"

/* --- 硬件 IO 映射 ---
 * 非 QS500 产品中，速度十位和个位共用普通三组扫描缓存：
 * T_SEG_* 表示十位数码管段位，U_SEG_* 表示个位数码管段位。
 */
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

/* 电量条和图标位定义，最终被合成为 DC 扫描组的图标缓存。 */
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
/* 挡位8显示字母 R（七段近似）：a、b、c、e、f、g 段点亮。 */
#define QS500_G8_CHAR_R         (QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_C | QS500_G8_SEG_E | QS500_G8_SEG_F | QS500_G8_SEG_G)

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
/* 速度个位显示字母 P：a、b、e、f、g 段点亮。 */
#define QS500_SPD_CHAR_P        (QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_E | QS500_SPD_SEG_F | QS500_SPD_SEG_G)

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

/* SOC 数码（第6页） */
#define QS500_SOC_HUND_ONE_DC20 QS500_U2_OUT(0)              /* SOC百位“1”上半段（DC20） */
#define QS500_SOC_HUND_ONE_DC21 QS500_U2_OUT(1)              /* SOC百位“1”下半段（DC21） */
#define QS500_SOC_HUND_ONE_MASK (QS500_U2_OUT(0) | QS500_U2_OUT(1)) /* SOC8百位，仅显示“1” */
static const uint16_t QS500_SOC_TENS_SEG_MAP[7] = {
    QS500_U2_OUT(2),  QS500_U2_OUT(3),  QS500_U2_OUT(4),  QS500_U2_OUT(5),
    QS500_U2_OUT(6),  QS500_U2_OUT(7),  QS500_U2_OUT(8)
};
static const uint16_t QS500_SOC_ONES_SEG_MAP[7] = {
    QS500_U2_OUT(9),  QS500_U2_OUT(10), QS500_U2_OUT(11), QS500_U2_OUT(12),
    QS500_U2_OUT(13), QS500_U2_OUT(14), QS500_U2_OUT(15)
};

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
#define QS500_DB_BATT_FRAME_MASK (QS500_U2_OUT(0) | QS500_U2_OUT(1) | QS500_U2_OUT(2) | QS500_U2_OUT(4) | \
                                  QS500_U2_OUT(5) | QS500_U2_OUT(6) | QS500_U2_OUT(8) | QS500_U2_OUT(9) | \
                                  QS500_U2_OUT(10) | QS500_U2_OUT(11) | QS500_U2_OUT(12) | QS500_U2_OUT(13))

/* --- LED3（U7） --- */
#define QS500_DB_ODO_ICON       QS500_U7_OUT(10)  /* ODO */
#define QS500_DB_KM_ICON        QS500_U7_OUT(11)  /* KM */
#define QS500_DC_MOTOR_FAULT    QS500_U7_OUT(0)   /* 电机故障 */
#define QS500_DC_CTRL_FAULT     QS500_U7_OUT(1)   /* 控制器故障 */
#define QS500_DC_BRAKE_FAULT    QS500_U7_OUT(2)   /* 刹车故障 */
#define QS500_DC_THROTTLE_FAULT QS500_U7_OUT(3)   /* 转把故障 */
#define QS500_DC_LOGO_MASK      (QS500_U7_OUT(4) | QS500_U7_OUT(5) | QS500_U7_OUT(6) | \
                                 QS500_U7_OUT(7) | QS500_U7_OUT(8) | QS500_U7_OUT(9))

/* 里程数码（第7页） */
static const uint16_t QS500_MILE_HUND_SEG_MAP_DA[7] = {
    QS500_U7_OUT(2), QS500_U7_OUT(3), QS500_U7_OUT(4), QS500_U7_OUT(5),
    QS500_U7_OUT(6), QS500_U7_OUT(7), QS500_U7_OUT(8)
};
static const uint16_t QS500_MILE_TENS_SEG_MAP_DA[7] = {
    QS500_U7_OUT(9),  QS500_U7_OUT(10), QS500_U7_OUT(11), QS500_U7_OUT(12),
    0U,               0U,               0U
};
static const uint16_t QS500_MILE_TENS_SEG_MAP_DB[7] = {
    0U,               0U,               0U,               0U,
    QS500_U7_OUT(0),  QS500_U7_OUT(1),  QS500_U7_OUT(2)
};
static const uint16_t QS500_MILE_ONES_SEG_MAP_DB[7] = {
    QS500_U7_OUT(3), QS500_U7_OUT(4), QS500_U7_OUT(5), QS500_U7_OUT(6),
    QS500_U7_OUT(7), QS500_U7_OUT(8), QS500_U7_OUT(9)
};
/* 里程个位字母 U：b/c/d/e/f 段点亮。用于电压档位阶段显示“48U/60U/72U”。 */
#define QS500_MILE_ONES_CHAR_U_DB (QS500_U7_OUT(4) | QS500_U7_OUT(5) | QS500_U7_OUT(6) | QS500_U7_OUT(7) | QS500_U7_OUT(8))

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

/* 速度区逐段点亮诊断用：索引 0~6 对应 a~g。 */
#if defined(PROJECT_TARGET_QS500) && (QS500_SPEED_DIAG_ENABLE == 1U) && (QS500_SPEED_DIAG_MODE == 1U)
static const uint16_t QS500_SPD_SEG_SINGLE_MASK[7] = {
    QS500_SPD_SEG_A,
    QS500_SPD_SEG_B,
    QS500_SPD_SEG_C,
    QS500_SPD_SEG_D,
    QS500_SPD_SEG_E,
    QS500_SPD_SEG_F,
    QS500_SPD_SEG_G
};
#endif

#if defined(PROJECT_TARGET_QS500) && (QS500_SPEED_DIAG_ENABLE == 1U) && \
    (QS500_SPEED_DIAG_MODE != 0U) && (QS500_SPEED_DIAG_MODE != 1U)
typedef struct {
    uint16_t u4_da;
    uint16_t u4_db;
    uint16_t u4_dc;
    uint16_t u2_da;
    uint16_t u2_db;
    uint16_t u2_dc;
    uint16_t u7_da;
    uint16_t u7_db;
    uint16_t u7_dc;
} QS500_DiagFrame_t;

/* 图标/灯位巡检帧：每帧只点亮一组关键位，便于实板对照排查映射。 */
static const QS500_DiagFrame_t QS500_LAMP_DIAG_FRAMES[] = {
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {QS500_DA_READY_1 | QS500_DA_READY_2, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    /* DA30/DA31 跨芯片定位：依次在 U4/U2/U7 的 DA 组点亮 OUT2/OUT3。 */
    {QS500_U4_OUT(2) | QS500_U4_OUT(3), 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, QS500_U2_OUT(2) | QS500_U2_OUT(3), 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, 0U, QS500_U7_OUT(2) | QS500_U7_OUT(3), 0U, 0U},
    {QS500_DA_LEFT_TURN, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {QS500_DA_RIGHT_TURN, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {QS500_DA_HEADLIGHT, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {QS500_DA_MARKER_LIGHT, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {QS500_DA_CRUISE, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {QS500_DA_GEAR_ICON | QS500_G8_SEG_A | QS500_G8_SEG_B | QS500_G8_SEG_C | QS500_G8_SEG_D | QS500_G8_SEG_E | QS500_G8_SEG_F | QS500_G8_SEG_G, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {0U, QS500_DB_FOG_LIGHT, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, QS500_DC_TCS, 0U, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, QS500_DC_KMH, 0U, 0U, 0U, 0U, 0U, 0U},
    {0U, QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_C | QS500_SPD_SEG_D | QS500_SPD_SEG_E | QS500_SPD_SEG_F | QS500_SPD_SEG_G, 0U, 0U, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, QS500_SPD_SEG_A | QS500_SPD_SEG_B | QS500_SPD_SEG_C | QS500_SPD_SEG_D | QS500_SPD_SEG_E | QS500_SPD_SEG_F | QS500_SPD_SEG_G, 0U, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, QS500_DA_UV_ICON, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, QS500_DA_SOC_LABEL, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, QS500_SOC_HUND_ONE_DC20, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, QS500_SOC_HUND_ONE_DC21, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, QS500_SOC_HUND_ONE_MASK, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, (QS500_U2_OUT(2) | QS500_U2_OUT(3) | QS500_U2_OUT(4) | QS500_U2_OUT(5) | QS500_U2_OUT(6) | QS500_U2_OUT(7) | QS500_U2_OUT(8)), 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, (QS500_U2_OUT(9) | QS500_U2_OUT(10) | QS500_U2_OUT(11) | QS500_U2_OUT(12) | QS500_U2_OUT(13) | QS500_U2_OUT(14) | QS500_U2_OUT(15)), 0U, 0U, 0U},
    {0U, 0U, 0U, QS500_DA_BATT_FRAME_MASK, QS500_DB_BATT_FRAME_MASK, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, (QS500_DA_BATT_FRAME_MASK | QS500_BATT_LV1 | QS500_BATT_LV2), (QS500_DB_BATT_FRAME_MASK | QS500_BATT_LV3 | QS500_BATT_LV4 | QS500_BATT_LV5), 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, QS500_BATT_LV1, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, QS500_BATT_LV2, 0U, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, QS500_BATT_LV3, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, QS500_BATT_LV4, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, QS500_BATT_LV5, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, QS500_DB_NFC_ICON, 0U, 0U, 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, QS500_DB_ODO_ICON, 0U},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, QS500_DB_KM_ICON, 0U},
    {0U, 0U, 0U, 0U, 0U, 0U, (QS500_U7_OUT(2) | QS500_U7_OUT(3) | QS500_U7_OUT(4) | QS500_U7_OUT(5) | QS500_U7_OUT(6) | QS500_U7_OUT(7) | QS500_U7_OUT(8)), 0U, 0U},
    {0U, 0U, 0U, 0U, 0U, 0U, (QS500_U7_OUT(9) | QS500_U7_OUT(10) | QS500_U7_OUT(11) | QS500_U7_OUT(12)), (QS500_U7_OUT(0) | QS500_U7_OUT(1) | QS500_U7_OUT(2)), 0U},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, (QS500_U7_OUT(3) | QS500_U7_OUT(4) | QS500_U7_OUT(5) | QS500_U7_OUT(6) | QS500_U7_OUT(7) | QS500_U7_OUT(8) | QS500_U7_OUT(9)), 0U},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, QS500_DC_MOTOR_FAULT},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, QS500_DC_CTRL_FAULT},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, QS500_DC_BRAKE_FAULT},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, QS500_DC_THROTTLE_FAULT},
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, QS500_DC_LOGO_MASK}
};
#endif

/* QS500 挡位 8 数码段码表：索引 0~9 对应显示数字 0~9。 */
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
#ifndef UI_BOOT_ODO_PREVIEW_MS
/* 自检+开机动画结束后，ODO 预览显示时长（毫秒）。 */
#define UI_BOOT_ODO_PREVIEW_MS   2000U
#endif

#ifndef UI_BOOT_SOC_ONLY
#define UI_BOOT_SOC_ONLY         1U
#endif

#ifndef FEATURE_QS500_SOC_FROM_ADC
#define FEATURE_QS500_SOC_FROM_ADC 0U
#endif

#if defined(PROJECT_TARGET_QS500)
#ifndef QS500_SPEED_DIAG_ENABLE
#define QS500_SPEED_DIAG_ENABLE 0U
#endif
#ifndef QS500_SPEED_DIAG_MODE
#define QS500_SPEED_DIAG_MODE 0U
#endif
#ifndef QS500_SPEED_DIAG_STEP_MS
#define QS500_SPEED_DIAG_STEP_MS 300U
#endif
#ifndef QS500_VOLTAGE_DIGIT_TEST_ENABLE
#define QS500_VOLTAGE_DIGIT_TEST_ENABLE 0U
#endif
#ifndef QS500_VOLTAGE_SET_PREVIEW_MS
#define QS500_VOLTAGE_SET_PREVIEW_MS 2000U
#endif
#ifndef QS500_SOC_DIGIT_ENABLE
#define QS500_SOC_DIGIT_ENABLE 1U
#endif
#ifndef QS500_NY8_FRAME_DEBUG_ENABLE
#define QS500_NY8_FRAME_DEBUG_ENABLE 0U
#endif
#ifndef QS500_NY8_FRAME_DEBUG_VIEW
#define QS500_NY8_FRAME_DEBUG_VIEW 0U
#endif
#ifndef QS500_NY8_FRAME_DEBUG_STEP_MS
#define QS500_NY8_FRAME_DEBUG_STEP_MS 200U
#endif
#ifndef QS500_ODO_RESET_HEADLIGHT_FLASH_TARGET
#define QS500_ODO_RESET_HEADLIGHT_FLASH_TARGET 7U
#endif
#ifndef QS500_ODO_RESET_ANIM_PHASE_MS
#define QS500_ODO_RESET_ANIM_PHASE_MS 200U
#endif
#ifndef QS500_ODO_RESET_FORCE_SPEED_ZERO_TEST
#define QS500_ODO_RESET_FORCE_SPEED_ZERO_TEST 0U
#endif
#ifndef QS500_YXT_UV_CONFIRM_FRAMES
/* YXT 欠压位连续确认次数：连续收到 N 次欠压位后，电量格进入欠压显示。 */
#define QS500_YXT_UV_CONFIRM_FRAMES 3U
#endif
#define QS500_ODO_RESET_ANIM_TOGGLE_COUNT 6U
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
/* 非 QS500 速度十位数码管段码表：索引 0~9 对应显示数字 0~9。 */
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

/* 非 QS500 速度个位数码管段码表：索引 0~9 对应显示数字 0~9。 */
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
/* 非 QS500 显示缓存：低频逻辑任务写入，高频扫描任务按组轮流输出。 */
static uint16_t g_display_buffer[NUM_SCAN_GROUPS];
#endif
#if defined(PROJECT_TARGET_QS500)
/* QS500 使用 “扫描组 x 芯片(U4/U2/U7)” 的三平面缓存。
 * 每个扫描组需要同时给级联的 U4、U2、U7 三片 SM16306 下发数据。
 */
static uint16_t g_qs500_scan_u4[NUM_SCAN_GROUPS];
static uint16_t g_qs500_scan_u2[NUM_SCAN_GROUPS];
static uint16_t g_qs500_scan_u7[NUM_SCAN_GROUPS];
#endif
/* UI 模块初始化标志，避免任务在驱动未准备好时直接刷新硬件。 */
static bool s_ui_is_inited = false;

/* 大灯当前状态：QS500 来自 NY8 灯测数据，非 QS500 可由 ADC 自动大灯任务维护。 */
static bool s_is_lamp_on = false;
#if (FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
/* 自动大灯关灯延时状态，防止环境光瞬间变亮就立即灭灯。 */
static bool s_is_lamp_off_pending = false;

/* 开始满足关灯条件的时间点，单位 ms。 */
static uint32_t s_lamp_off_start_ms = 0;
#endif

/* 上电全灯自检状态，用于先确认灯板和扫描链路是否正常。 */
static bool s_poweron_selftest_active = false;

/* 上电全灯自检开始时间，单位 ms。 */
static uint32_t s_poweron_selftest_start_ms = 0;

/* 开机显示动画状态，动画期间显示值会从预设值逐步过渡到真实业务值。 */
static bool s_boot_display_active = false;

/* 开机动画中的速度显示值。 */
static uint8_t s_boot_speed_display = UI_BOOT_SPEED_START;

/* 开机动画中的 SOC 显示档位。 */
static uint8_t s_boot_soc_display = UI_BOOT_SOC_START;
#if !UI_BOOT_SOC_ONLY
/* 速度动画步进计数，控制速度下降的节奏。 */
static uint8_t s_boot_speed_tick = 0;
#endif

/* SOC 动画步进计数，控制电量格下降的节奏。 */
static uint8_t s_boot_soc_tick = 0;

/* SOC 满格保持阶段开始时间，单位 ms。 */
static uint32_t s_boot_soc_hold_start_ms = 0;
#if defined(PROJECT_TARGET_QS500)
/* QS500 转向灯闪烁当前相位：true 表示亮相位，false 表示灭相位。 */
static bool s_turn_blink_on = true;

/* QS500 转向灯上一次相位切换时间，单位 ms。 */
static uint32_t s_turn_blink_last_ms = 0;

/* QS500 里程显示阶段状态：false=尚未开始，true=已进入 ODO/TRIP 阶段控制。 */
static bool s_qs500_mileage_phase_started = false;

/* QS500 里程显示阶段起始时间戳（ms），用于控制 ODO 预览 2 秒后切到 TRIP。 */
static uint32_t s_qs500_mileage_phase_start_ms = 0U;

/* QS500 清零动画结束后，一次性跳过“电压档位预览”阶段。 */
static bool s_qs500_skip_voltage_preview_once = false;

/* QS500 ODO 清零手势是否允许触发：上电默认允许，速度>0 或触发一次后锁定。 */
static bool s_qs500_odo_reset_armed = true;

/* QS500 ODO 清零手势是否正在跟踪：只在“右转+速度0+灯测有效”窗口内跟踪大灯沿。 */
static bool s_qs500_odo_reset_tracking = false;

/* QS500 ODO 清零手势：已计数的大灯“灭->亮”沿次数。 */
static uint8_t s_qs500_odo_reset_flash_count = 0U;

/* QS500 ODO 清零手势：上一次大灯状态，用于沿检测。 */
static bool s_qs500_odo_reset_last_headlight_on = false;

/* QS500 ODO 清零后的“888”闪烁提示动画状态。 */
static bool s_qs500_odo_reset_anim_active = false;
static bool s_qs500_odo_reset_anim_visible = false;
static uint8_t s_qs500_odo_reset_anim_toggle_count = 0U;
static uint32_t s_qs500_odo_reset_anim_last_ms = 0U;

/* YXT 欠压位连续确认计数：用于“连续3帧欠压后再触发电量格欠压显示”。 */
static uint8_t s_qs500_yxt_uv_on_count = 0U;
static bool s_qs500_yxt_uv_confirmed = false;
#endif

/* 系统 1ms Tick，由 BSP 定时器维护，供 UI 动画、闪烁和延时判断使用。 */
extern volatile uint32_t sys_tick_1ms;

#if defined(PROJECT_TARGET_QS500)
/* 里程数字中“空白位”标记，表示该位不显示（用于抑制前导 0）。 */
#define QS500_DIGIT_BLANK        (0xFFU)

/* 七段码位图（bit0~bit6 对应 a~g），用于把 0~9 统一映射到不同数码位置。 */
static const uint8_t QS500_DIGIT_SEG_PATTERN[10] = {
    0x3FU, 0x06U, 0x5BU, 0x4FU, 0x66U, 0x6DU, 0x7DU, 0x07U, 0x7FU, 0x6FU
};

/**
 * @brief 将 0~9 的标准七段码通过指定段位映射表转换成目标位图。
 * @param digit 数字 0~9。
 * @param seg_map 7 段映射表，索引 0~6 对应 a~g。
 * @retval uint16_t 当前数码位需要点亮的掩码。
 */
static uint16_t QS500_BuildDigitMaskByMap(uint8_t digit, const uint16_t seg_map[7])
{
    uint16_t mask = 0U;
    uint8_t i;
    uint8_t pattern;

    if (digit > 9U) {
        return 0U;
    }

    pattern = QS500_DIGIT_SEG_PATTERN[digit];
    for (i = 0U; i < 7U; i++) {
        if ((pattern & (uint8_t)(1U << i)) != 0U) {
            mask |= seg_map[i];
        }
    }
    return mask;
}

/**
 * @brief 把 km 整数格式化为固定 5 位数字（保留前导 0）。
 * @param km_val 输入公里值（仅取最低 5 位）。
 * @param digits5 输出 5 位数组，元素范围 0~9。
 * @note 规则：仅保留最低 5 位，例如 23km 显示为 00023。
 */
static void QS500_FormatKmTo5Digits(uint32_t km_val, uint8_t digits5[5])
{
    uint8_t idx;
    uint32_t value = km_val % 100000UL;

    for (idx = 0U; idx < 5U; idx++) {
        digits5[idx] = 0U;
    }

    for (idx = 5U; idx > 0U; idx--) {
        digits5[idx - 1U] = (uint8_t)(value % 10UL);
        value /= 10UL;
    }

}

#if defined(PROJECT_TARGET_QS500) && (QS500_SOC_DIGIT_ENABLE == 1U) && \
    (QS500_VOLTAGE_DIGIT_TEST_ENABLE == 0U)
/**
 * @brief 把 SOC 百分比格式化成三位十进制并抑制无效前导 0。
 * @param soc_percent SOC 百分比，范围 0~100（超范围会被限幅）。
 * @param digits3 输出三位数字：百位/十位/个位，元素为 0~9 或 QS500_DIGIT_BLANK。
 * @note 规则：
 *       1) 100 显示为 "100"；
 *       2) 0~99 显示为两位或一位（前导 0 空白）；
 *       3) 0 显示为 "0"（十位、百位置空）。
 */
static void QS500_FormatSocPercentTo3Digits(uint8_t soc_percent, uint8_t digits3[3])
{
    uint8_t val = soc_percent;
    uint8_t hundreds;
    uint8_t tens;
    uint8_t ones;

    if (val > 100U) {
        val = 100U;
    }

    hundreds = (uint8_t)(val / 100U);
    tens = (uint8_t)((val / 10U) % 10U);
    ones = (uint8_t)(val % 10U);

    digits3[0] = (hundreds > 0U) ? hundreds : QS500_DIGIT_BLANK;
    if (digits3[0] != QS500_DIGIT_BLANK) {
        digits3[1] = tens;
    } else {
        digits3[1] = (tens > 0U) ? tens : QS500_DIGIT_BLANK;
    }
    digits3[2] = ones;
}
#endif

/**
 * @brief 将里程三位数字写入 U7（百位 DA、十位 DA+DB、个位 DB）。
 * @param digit_hund 百位数字（0~9 或 QS500_DIGIT_BLANK）。
 * @param digit_tens 十位数字（0~9 或 QS500_DIGIT_BLANK）。
 * @param digit_ones 个位数字（0~9 或 QS500_DIGIT_BLANK）。
 * @param u7_da U7-DA 缓存，函数会按位叠加。
 * @param u7_db U7-DB 缓存，函数会按位叠加。
 */
static void QS500_ApplyMileage3DigitsToU7(uint8_t digit_hund, uint8_t digit_tens, uint8_t digit_ones, uint16_t *u7_da, uint16_t *u7_db)
{
    if (digit_hund <= 9U) {
        *u7_da |= QS500_BuildDigitMaskByMap(digit_hund, QS500_MILE_HUND_SEG_MAP_DA);
    }
    if (digit_tens <= 9U) {
        *u7_da |= QS500_BuildDigitMaskByMap(digit_tens, QS500_MILE_TENS_SEG_MAP_DA);
        *u7_db |= QS500_BuildDigitMaskByMap(digit_tens, QS500_MILE_TENS_SEG_MAP_DB);
    }
    if (digit_ones <= 9U) {
        *u7_db |= QS500_BuildDigitMaskByMap(digit_ones, QS500_MILE_ONES_SEG_MAP_DB);
    }
}

/**
 * @brief 将 SOC 三位数字写入 U2-DC 组。
 * @param digits3 三位数字（百位/十位/个位），元素为 0~9 或 QS500_DIGIT_BLANK。
 * @param u2_dc U2-DC 缓存，函数会按位叠加。
 */
static void QS500_ApplySoc3DigitsToU2(const uint8_t digits3[3], uint16_t *u2_dc)
{
    if (digits3[0] != QS500_DIGIT_BLANK) {
        *u2_dc |= QS500_SOC_HUND_ONE_MASK;
    }
    if (digits3[1] <= 9U) {
        *u2_dc |= QS500_BuildDigitMaskByMap(digits3[1], QS500_SOC_TENS_SEG_MAP);
    }
    if (digits3[2] <= 9U) {
        *u2_dc |= QS500_BuildDigitMaskByMap(digits3[2], QS500_SOC_ONES_SEG_MAP);
    }
}

#if defined(PROJECT_TARGET_QS500) && (QS500_VOLTAGE_DIGIT_TEST_ENABLE == 1U)
/**
 * @brief 将电池电压按整数 V 显示到里程十位和个位。
 * @param voltage_10mv 电池电压，单位 10mV（例如 6200 表示 62.00V）。
 * @param u7_da U7-DA 缓存，函数会按位叠加（写里程十位部分）。
 * @param u7_db U7-DB 缓存，函数会按位叠加（写里程十位/个位部分）。
 * @note 显示位序：十位->里程十位，个位->里程个位；SOC 个位和里程百位保持空白。
 */
static void QS500_ApplyVoltage2DigitsToOdo(uint16_t voltage_10mv, uint16_t *u7_da, uint16_t *u7_db)
{
    uint8_t d1;
    uint8_t d0;
    uint16_t voltage_v = (uint16_t)(voltage_10mv / 100U);

    if (voltage_v > 99U) {
        voltage_v = 99U;
    }

    d1 = (uint8_t)(voltage_v / 10U);
    d0 = (uint8_t)(voltage_v % 10U);

    QS500_ApplyMileage3DigitsToU7(QS500_DIGIT_BLANK, d1, d0, u7_da, u7_db);
}
#endif

/**
 * @brief 重置 ODO 清零手势跟踪状态。
 * @param rearm true=重置后重新允许触发；false=仅清空过程状态，不改 armed。
 */
static void QS500_ResetOdoResetGesture(bool rearm)
{
    s_qs500_odo_reset_tracking = false;
    s_qs500_odo_reset_flash_count = 0U;
    s_qs500_odo_reset_last_headlight_on = false;
    if (rearm) {
        s_qs500_odo_reset_armed = true;
    }
}

/**
 * @brief 启动 ODO 清零提示动画（ODO 6 位显示“8”闪烁三次）。
 */
static void QS500_StartOdoResetAnimation(void)
{
    s_qs500_odo_reset_anim_active = true;
    s_qs500_odo_reset_anim_visible = true;
    s_qs500_odo_reset_anim_toggle_count = 0U;
    s_qs500_odo_reset_anim_last_ms = sys_tick_1ms;
}

/**
 * @brief 更新 ODO 清零提示动画节拍。
 */
static void QS500_UpdateOdoResetAnimation(void)
{
    uint32_t now_ms;

    if (!s_qs500_odo_reset_anim_active) {
        return;
    }

    now_ms = sys_tick_1ms;
    if ((now_ms - s_qs500_odo_reset_anim_last_ms) < QS500_ODO_RESET_ANIM_PHASE_MS) {
        return;
    }

    s_qs500_odo_reset_anim_last_ms = now_ms;
    s_qs500_odo_reset_anim_visible = !s_qs500_odo_reset_anim_visible;
    s_qs500_odo_reset_anim_toggle_count++;
    if (s_qs500_odo_reset_anim_toggle_count >= QS500_ODO_RESET_ANIM_TOGGLE_COUNT) {
        s_qs500_odo_reset_anim_active = false;
        s_qs500_odo_reset_anim_visible = false;
        s_qs500_mileage_phase_started = false;
        s_qs500_mileage_phase_start_ms = now_ms;
        s_qs500_skip_voltage_preview_once = true;
    }
}

/**
 * @brief 处理“右转 + 大灯闪 7 次”的 ODO 清零手势。
 * @param speed_kmh 当前速度（km/h），要求全程保持 0 才允许触发。
 */
static void QS500_HandleOdoResetGesture(uint8_t speed_kmh)
{
    bool lamp_valid = g_ny8_lamp_data.valid;
    bool right_turn_on = g_ny8_lamp_data.right_turn;
    bool headlight_on = g_ny8_lamp_data.headlight;
    bool eligible = (lamp_valid && right_turn_on && (speed_kmh == 0U));

    if (speed_kmh > 0U) {
        s_qs500_odo_reset_armed = false;
        QS500_ResetOdoResetGesture(false);
        return;
    }

    if (!s_qs500_odo_reset_armed) {
        return;
    }

    if (!eligible) {
        QS500_ResetOdoResetGesture(false);
        return;
    }

    if (!s_qs500_odo_reset_tracking) {
        s_qs500_odo_reset_tracking = true;
        s_qs500_odo_reset_last_headlight_on = headlight_on;
        s_qs500_odo_reset_flash_count = 0U;
        return;
    }

    if (headlight_on && !s_qs500_odo_reset_last_headlight_on) {
        s_qs500_odo_reset_flash_count++;
        if (s_qs500_odo_reset_flash_count >= QS500_ODO_RESET_HEADLIGHT_FLASH_TARGET) {
            App_ODO_ClearAll();
            s_qs500_odo_reset_armed = false;
            QS500_ResetOdoResetGesture(false);
            QS500_StartOdoResetAnimation();
            return;
        }
    }

    s_qs500_odo_reset_last_headlight_on = headlight_on;
}
#endif

/**
 * @brief 触发开机显示动画。
 * @note 动画状态只影响显示缓存的生成，不直接刷新硬件；真正输出由 Task_DisplayUpdate() 完成。
 */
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
    /* 每次进入开机动画时复位里程显示阶段，使动画结束后重新走 ODO 预览。 */
    s_qs500_mileage_phase_started = false;
    s_qs500_mileage_phase_start_ms = sys_tick_1ms;
    s_qs500_skip_voltage_preview_once = false;
    QS500_ResetOdoResetGesture(true);
    s_qs500_odo_reset_anim_active = false;
    s_qs500_odo_reset_anim_visible = false;
    s_qs500_odo_reset_anim_toggle_count = 0U;
    s_qs500_odo_reset_anim_last_ms = sys_tick_1ms;
#endif
}

/**
 * @brief 触发全灯自检流程。
 * @note 自检期间会覆盖正常业务显示，持续 UI_POWERON_SELFTEST_DURATION_MS 后自动退出。
 */
void App_UI_EnterSelfTest(void) {
    s_poweron_selftest_active = true;
    s_poweron_selftest_start_ms = sys_tick_1ms;
    s_boot_display_active = false;
#if defined(PROJECT_TARGET_QS500)
    /* 自检重新开始时，同步清零里程阶段状态。 */
    s_qs500_mileage_phase_started = false;
    s_qs500_mileage_phase_start_ms = sys_tick_1ms;
    s_qs500_skip_voltage_preview_once = false;
    QS500_ResetOdoResetGesture(true);
    s_qs500_odo_reset_anim_active = false;
    s_qs500_odo_reset_anim_visible = false;
    s_qs500_odo_reset_anim_toggle_count = 0U;
    s_qs500_odo_reset_anim_last_ms = sys_tick_1ms;
#endif
}

/**
 * @brief 初始化 UI 显示模块。
 * @note 只执行一次：先清空 SM16306 输出和显示缓存，再进入上电全灯自检状态。
 */
void App_UI_Init(void) {
    if (s_ui_is_inited) return;

    /* 1. 硬件驱动层配置：先把外部显示驱动输出清零，再打开显示输出。 */

#if defined(PROJECT_TARGET_QS500)
    /* QS500 级联三片 SM16306，需要同时把 U4/U2/U7 输出清零。 */
    Drv_SM16306_WriteChain3(0x0000U, 0x0000U, 0x0000U);
#else
    /* 非 QS500 单片 SM16306 初始清零。 */
    Drv_SM16306_Write(0x0000);
#endif
    /* 清零后再开启 OE 输出，避免上电残留位短暂点亮。 */
    Drv_SM16306_DisplayControl(true);

    /* 2. 应用业务层配置：清空 RAM 中的显示缓存，避免初始化前的残留位被扫描输出。 */
    for(int i = 0; i < NUM_SCAN_GROUPS; i++) {
#if !defined(PROJECT_TARGET_QS500)
        g_display_buffer[i] = 0;
#endif
#if defined(PROJECT_TARGET_QS500)
        g_qs500_scan_u4[i] = 0U;
        g_qs500_scan_u2[i] = 0U;
        g_qs500_scan_u7[i] = 0U;
#endif
    }

    /* 默认上电先走全灯自检，开机动画逻辑保留但不自动触发。 */
    s_poweron_selftest_active = true;
    s_poweron_selftest_start_ms = sys_tick_1ms;
    s_boot_display_active = false;
#if defined(PROJECT_TARGET_QS500)
    s_turn_blink_on = true;
    s_turn_blink_last_ms = sys_tick_1ms;
    /* 上电初始化后，等待自检/动画结束再启动 ODO 预览计时。 */
    s_qs500_mileage_phase_started = false;
    s_qs500_mileage_phase_start_ms = sys_tick_1ms;
    s_qs500_skip_voltage_preview_once = false;
    QS500_ResetOdoResetGesture(true);
    s_qs500_odo_reset_anim_active = false;
    s_qs500_odo_reset_anim_visible = false;
    s_qs500_odo_reset_anim_toggle_count = 0U;
    s_qs500_odo_reset_anim_last_ms = sys_tick_1ms;
#endif
#if defined(PROJECT_TARGET_QS500)
    /* QS500 起板阶段：自检先全亮，便于快速确认 U4/U2/U7 级联链路和 DA/DB/DC 扫描链路。 */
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
    s_ui_is_inited = true;
}

/**
 * @brief UI 逻辑刷新任务。
 * @note 建议由调度器以 50ms~100ms 的低频周期调用。该任务不直接操作扫描 GPIO，
 *       只根据业务状态生成显示缓存；高频 Task_DisplayUpdate() 再把缓存输出到硬件。
 *
 * 任务执行优先级：
 * 1. 未初始化时先初始化并退出本轮；
 * 2. 上电自检期间强制全亮；
 * 3. 系统错误优先显示错误码；
 * 4. QS500 NFC 工作模式可覆盖正常显示，如关机消隐、学习卡闪烁；
 * 5. 正常模式下把速度、SOC、灯光、故障、NFC 等业务状态合成为显示位图。
 *
 * 输入来源：
 * - g_yxt_data：速度、档位、低压/刹车/故障等一线通业务状态。
 * - g_ny8_lamp_data：QS500 左右转、示廓灯、大灯等灯测状态。
 * - g_app_nfc_biz_status/App_Work_GetMode()：NFC 图标、学习卡提示和关机消隐。
 * - bsp_adc_get_qs500_soc_state()：QS500 ADC 电门电量显示状态。
 *
 * 输出去向：
 * - 非 QS500 写入 g_display_buffer[DA/DB/DC]。
 * - QS500 写入 g_qs500_scan_u4/u2/u7 三片级联缓存。
 * 物理刷新统一交给 Task_DisplayUpdate()，因此本任务可以低频运行。
 */
void App_UI_Logic_Task(void) {
#if defined(PROJECT_TARGET_QS500)
    bool qs500_yxt_offline_fallback = false;
#endif
    /* 1. 防御性懒初始化：调度器可能先于显式初始化调用 UI 任务，这里保证缓存和驱动已就绪。 */
    if (!s_ui_is_inited) {
        App_UI_Init();
        return;
    }

#if defined(PROJECT_TARGET_QS500) && (QS500_SPEED_DIAG_ENABLE == 1U)
    /* QS500 速度区临时诊断：
     * 该分支直接构建速度显示位图并返回，绕开业务状态机，便于快速定位段位映射/级联问题。
     */
    {
        static uint32_t s_diag_last_ms = 0U;
        static uint8_t s_diag_speed = 1U;
        static uint8_t s_diag_phase = 0U;
        uint16_t u4_db = 0U;
        uint16_t u4_dc = QS500_DC_KMH;

        if ((sys_tick_1ms - s_diag_last_ms) >= QS500_SPEED_DIAG_STEP_MS) {
            s_diag_last_ms = sys_tick_1ms;
#if (QS500_SPEED_DIAG_MODE == 0U)
            s_diag_speed++;
            if (s_diag_speed > 99U) {
                s_diag_speed = 1U;
            }
#elif (QS500_SPEED_DIAG_MODE == 1U)
            s_diag_phase++;
            if (s_diag_phase >= 16U) {
                s_diag_phase = 0U;
            }
#else
            s_diag_phase++;
            if (s_diag_phase >= (uint8_t)(sizeof(QS500_LAMP_DIAG_FRAMES) / sizeof(QS500_LAMP_DIAG_FRAMES[0]))) {
                s_diag_phase = 0U;
            }
#endif
        }

#if (QS500_SPEED_DIAG_MODE == 0U)
        u4_db = QS500_SPD_DIGIT_MASK[(s_diag_speed / 10U) % 10U];
        u4_dc |= QS500_SPD_DIGIT_MASK[s_diag_speed % 10U];
#elif (QS500_SPEED_DIAG_MODE == 1U)
        if (s_diag_phase < 7U) {
            u4_db = QS500_SPD_SEG_SINGLE_MASK[s_diag_phase];
        } else if (s_diag_phase < 14U) {
            u4_dc |= QS500_SPD_SEG_SINGLE_MASK[s_diag_phase - 7U];
        } else if (s_diag_phase == 14U) {
            u4_db = QS500_SPD_DIGIT_MASK[8U];
            u4_dc |= QS500_SPD_DIGIT_MASK[8U];
        }
#else
        g_qs500_scan_u4[QS500_GROUP_DA] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u4_da;
        g_qs500_scan_u4[QS500_GROUP_DB] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u4_db;
        g_qs500_scan_u4[QS500_GROUP_DC] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u4_dc;
        g_qs500_scan_u2[QS500_GROUP_DA] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u2_da;
        g_qs500_scan_u2[QS500_GROUP_DB] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u2_db;
        g_qs500_scan_u2[QS500_GROUP_DC] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u2_dc;
        g_qs500_scan_u7[QS500_GROUP_DA] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u7_da;
        g_qs500_scan_u7[QS500_GROUP_DB] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u7_db;
        g_qs500_scan_u7[QS500_GROUP_DC] = QS500_LAMP_DIAG_FRAMES[s_diag_phase].u7_dc;
#endif

#if (QS500_SPEED_DIAG_MODE == 0U) || (QS500_SPEED_DIAG_MODE == 1U)
        g_qs500_scan_u4[QS500_GROUP_DA] = 0U;
        g_qs500_scan_u4[QS500_GROUP_DB] = u4_db;
        g_qs500_scan_u4[QS500_GROUP_DC] = u4_dc;
        g_qs500_scan_u2[QS500_GROUP_DA] = 0U;
        g_qs500_scan_u2[QS500_GROUP_DB] = 0U;
        g_qs500_scan_u2[QS500_GROUP_DC] = 0U;
        g_qs500_scan_u7[QS500_GROUP_DA] = 0U;
        g_qs500_scan_u7[QS500_GROUP_DB] = 0U;
        g_qs500_scan_u7[QS500_GROUP_DC] = 0U;
#endif
        return;
    }
#endif

    /* 2. 上电自检阶段：显示全亮，用于产测/起板时确认灯段、图标、扫描组是否都能点亮。
     * 自检期间不显示真实电量格；待自检结束后再快速刷新真实电压并进入业务显示。
     */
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
        /* 自检结束瞬间主动做一次快速采样，避免切到业务显示后电量格仍滞后。 */
        bsp_adc_battery_force_update_fast();

        /* 自检结束后直接切入真实值显示，不自动播放开机动画。 */
        s_boot_display_active = false;
    }

    /* 3. 错误显示处理：
     * - 非 QS500：保持 E1 覆盖显示并直接退出；
     * - QS500：E1(一线通离线)改为“离线默认值回退”继续走完整显示链路。
     */
    switch (g_dash_error_state) {
        case DASH_ERR_E1_YXT_OFFLINE:
#if defined(PROJECT_TARGET_QS500)
            /* QS500 离线显示策略：
             * 不再提前退出为“只亮 KM/H”，改为走完整显示链路并使用离线默认值回退，
             * 让速度/里程/电压(ADC)等基础信息保持可读。
             */
            qs500_yxt_offline_fallback = true;
            break;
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

        /* 4. QS500 关机/待机模式：UI 层直接消隐所有扫描缓存。
         * 这里不关闭 SM16306 驱动输出，只把缓存清零，后续物理扫描仍保持正常节奏。
         */
        if (work_mode == APP_WORK_MODE_OFF) {
            /* 进入 OFF 后清除里程阶段，保证下一次上电会再次先显示 ODO 预览。 */
            s_qs500_mileage_phase_started = false;
            s_qs500_mileage_phase_start_ms = sys_tick_1ms;
            s_qs500_skip_voltage_preview_once = false;
            QS500_ResetOdoResetGesture(true);
            s_qs500_odo_reset_anim_active = false;
            s_qs500_odo_reset_anim_visible = false;
            s_qs500_odo_reset_anim_toggle_count = 0U;
            s_qs500_odo_reset_anim_last_ms = sys_tick_1ms;
            /* OFF 模式下可选显示“刷卡未匹配”短提示：
             * - 由 AppWork 维护 500ms 提示窗口；
             * - 这里仅负责把窗口状态映射成 NFC 图标闪烁。
             */
            bool off_unmatch_hint = App_Work_IsOffUnmatchHintActive();
            g_qs500_scan_u4[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u4[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u4[QS500_GROUP_DC] = 0U;
            g_qs500_scan_u2[QS500_GROUP_DA] = 0U;
            /* 120ms 节拍闪烁：OFF 保持全灭，仅在提示窗口时闪 NFC 图标。 */
            g_qs500_scan_u2[QS500_GROUP_DB] = (off_unmatch_hint && ((sys_tick_1ms / 120U) % 2U == 0U))
                                              ? QS500_DB_NFC_ICON
                                              : 0U;
            g_qs500_scan_u2[QS500_GROUP_DC] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DA] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DB] = 0U;
            g_qs500_scan_u7[QS500_GROUP_DC] = 0U;
            return;
        }

        /* 5. QS500 学习卡模式：只保留 READY/SOC 等少量提示位，并闪烁 NFC 图标。
         * 这样用户能看到设备处于等待刷卡的状态，同时不显示正常行驶数据。
         */
        if (work_mode == APP_WORK_MODE_LEARN_CARD) {
            /* 学卡模式不显示里程，离开该模式后重新走 ODO 预览。 */
            s_qs500_mileage_phase_started = false;
            s_qs500_mileage_phase_start_ms = sys_tick_1ms;
            s_qs500_skip_voltage_preview_once = false;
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

    /* 6. 读取正常显示数据源。
     * target_speed 来自一线通解析结果；display_soc 默认来自一线通 SOC，
     * QS500 可切换为 ADC 电门电量映射后的 SOC 档位。
     */
    uint8_t target_speed = g_yxt_data.speed;
    uint8_t display_soc = g_yxt_data.soc;

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_BATT_FROM_ADC
    display_soc = bsp_adc_get_qs500_soc_state();
#endif
#if defined(PROJECT_TARGET_QS500)
    if (qs500_yxt_offline_fallback) {
        target_speed = 0U;
#if !FEATURE_QS500_BATT_FROM_ADC
        /* 未使用 ADC 电量来源时，YXT 离线按欠压态回退显示。 */
        display_soc = UI_SOC_LT10_BLINK;
#endif
    }
#endif
#if defined(PROJECT_TARGET_QS500) && (QS500_ODO_RESET_FORCE_SPEED_ZERO_TEST == 1U)
    target_speed = 0U;
#endif
#if defined(PROJECT_TARGET_QS500)
    QS500_HandleOdoResetGesture(target_speed);
    QS500_UpdateOdoResetAnimation();
#endif

    /* 限幅：显示硬件只支持两位速度和 0~6 的 SOC 显示状态。 */
    if (target_speed > 99U) target_speed = 99U;
    if (display_soc > UI_SOC_MAX_LEVEL) display_soc = UI_SOC_MAX_LEVEL;

    /* 7. 开机动画处理。
     * 动画期间不直接使用真实值，而是用 s_boot_*_display 逐步靠近真实值。
     * 这样上电后电量格/速度不会突兀跳变；动画结束后再完全跟随真实业务数据。
     */
    if (s_boot_display_active) {
#if UI_BOOT_SOC_ONLY
        /* 当前产品配置为只做 SOC 动画，速度直接显示真实值。 */
        s_boot_speed_display = target_speed;
#else
        /* 速度动画：从预设速度逐步下降到真实速度；如果真实速度更大，则直接跟随真实值。 */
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

        /* SOC 动画：先保持满格一段时间，再逐步下降到真实 SOC 档位。
         * 差距较大时使用更快步进，减少用户等待；接近目标后放慢，显示更平滑。
         */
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

        /* 速度和 SOC 都追到真实值后，关闭开机动画，后续完全显示实时业务状态。 */
        if ((s_boot_speed_display == target_speed) && (s_boot_soc_display == display_soc)) {
            s_boot_display_active = false;
        }
    }

    /* 8. 本轮最终显示值：动画期间取动画值，非动画期间取真实业务值。 */
    uint8_t current_speed = s_boot_display_active ? s_boot_speed_display : target_speed;
    uint8_t current_soc = s_boot_display_active ? s_boot_soc_display : display_soc;

#if defined(PROJECT_TARGET_QS500)
    bool yxt_tcs = g_yxt_data.is_tcs;
    uint8_t yxt_gear = g_yxt_data.gear;
    bool yxt_parking = g_yxt_data.is_parking;
    bool yxt_reverse = g_yxt_data.is_reverse;
    bool yxt_under_vol = g_yxt_data.is_under_vol;
    bool yxt_motor_fault = g_yxt_data.is_motor_fault;
    bool yxt_controller_fault = g_yxt_data.is_controller_fault;
    bool yxt_brake_fault = g_yxt_data.is_brake;
    bool yxt_throttle_fault = g_yxt_data.is_throttle_fault;
#if (QS500_SOC_DIGIT_ENABLE == 1U) && (QS500_VOLTAGE_DIGIT_TEST_ENABLE == 0U)
    uint8_t yxt_soc_percent = g_yxt_data.soc_percent;
#endif

    if (qs500_yxt_offline_fallback) {
        yxt_tcs = false;
        yxt_gear = 0U;
        yxt_parking = false;
        yxt_reverse = false;
        yxt_under_vol = false;
        yxt_motor_fault = false;
        yxt_controller_fault = false;
        yxt_brake_fault = false;
        yxt_throttle_fault = false;
#if (QS500_SOC_DIGIT_ENABLE == 1U) && (QS500_VOLTAGE_DIGIT_TEST_ENABLE == 0U)
        yxt_soc_percent = 0U;
#endif
    }

    /* 欠压显示最高优先级：
     * 连续收到 YXT 欠压位 N 次后，强制电量格进入欠压显示态；
     * 只要欠压位中断（变 0），立即清除确认态并恢复普通电量显示。
     */
    if (yxt_under_vol) {
        if (s_qs500_yxt_uv_on_count < QS500_YXT_UV_CONFIRM_FRAMES) {
            s_qs500_yxt_uv_on_count++;
        }
        if (s_qs500_yxt_uv_on_count >= QS500_YXT_UV_CONFIRM_FRAMES) {
            s_qs500_yxt_uv_confirmed = true;
        }
    } else {
        s_qs500_yxt_uv_on_count = 0U;
        s_qs500_yxt_uv_confirmed = false;
    }
    if (s_qs500_yxt_uv_confirmed) {
        current_soc = UI_SOC_LT10_BLINK;
    }

    /* QS500:
     * 按扫描组分别构建 U4/U2/U7 三片数据。这里先在局部变量中拼出
     * DA/DB/DC 三组位图，最后一次性写入全局扫描缓存，避免中间状态被高频扫描任务读到。
     */
    static uint8_t ui_blink_cnt = 0U;
    ui_blink_cnt++;

#if !QS500_VOLTAGE_DIGIT_TEST_ENABLE
    /* 数码区阶段控制：
     * 1) 自检/开机动画后，里程三位先显示电压档位（48U/60U/72U）；
     * 2) 随后 SOC 三位+里程三位联合显示 5 位总里程 ODO（保留前导 0）；
     * 3) 之后长期显示 TRIP 小计里程三位（保留前导 0），SOC 数字按配置关闭或显示。
     */
    bool use_mileage_view = false;
    bool use_soc_digit_view = false;
    bool show_odo_icon = false;
    bool show_km_icon = true;
    bool show_soc_label = false;
    bool show_voltage_set_u_char = false;
    uint8_t mileage_digits3[3] = {QS500_DIGIT_BLANK, QS500_DIGIT_BLANK, QS500_DIGIT_BLANK};
    uint8_t mileage_digits5[5] = {QS500_DIGIT_BLANK, QS500_DIGIT_BLANK, QS500_DIGIT_BLANK, QS500_DIGIT_BLANK, QS500_DIGIT_BLANK};
    uint8_t soc_digits3[3] = {QS500_DIGIT_BLANK, QS500_DIGIT_BLANK, 0U};
    if (!s_poweron_selftest_active && !s_boot_display_active) {
        App_Work_Mode_t ui_mode = App_Work_GetMode();
        if ((ui_mode == APP_WORK_MODE_WORK) || (ui_mode == APP_WORK_MODE_ERROR) || (target_speed > 0U)) {
            if (!s_qs500_mileage_phase_started) {
                s_qs500_mileage_phase_started = true;
                s_qs500_mileage_phase_start_ms = sys_tick_1ms;
                if (s_qs500_skip_voltage_preview_once) {
                    if (s_qs500_mileage_phase_start_ms >= QS500_VOLTAGE_SET_PREVIEW_MS) {
                        s_qs500_mileage_phase_start_ms -= QS500_VOLTAGE_SET_PREVIEW_MS;
                    } else {
                        s_qs500_mileage_phase_start_ms = 0U;
                    }
                    s_qs500_skip_voltage_preview_once = false;
                }
            }

            use_mileage_view = true;
            {
                uint32_t phase_elapsed_ms = sys_tick_1ms - s_qs500_mileage_phase_start_ms;
                if (phase_elapsed_ms < QS500_VOLTAGE_SET_PREVIEW_MS) {
                    uint8_t bat_set = bsp_adc_get_battery_set();
                    uint8_t bat_voltage_set = 60U;
                    if (bat_set == 0U) {
                        bat_voltage_set = 48U;
                    } else if (bat_set == 2U) {
                        bat_voltage_set = 72U;
                    }
                    mileage_digits3[0] = (uint8_t)(bat_voltage_set / 10U);
                    mileage_digits3[1] = (uint8_t)(bat_voltage_set % 10U);
                    mileage_digits3[2] = QS500_DIGIT_BLANK;
                    show_km_icon = false;
                    use_soc_digit_view = false;
                    show_voltage_set_u_char = true;
                } else if (phase_elapsed_ms < (QS500_VOLTAGE_SET_PREVIEW_MS + UI_BOOT_ODO_PREVIEW_MS)) {
                    QS500_FormatKmTo5Digits(App_ODO_GetTotal01km() / 10UL, mileage_digits5);
                    /* 总里程阶段：点亮 SOC 百位“1”段，作为左侧辅助位。 */
                    soc_digits3[0] = 1U;
                    soc_digits3[1] = mileage_digits5[0];
                    soc_digits3[2] = mileage_digits5[1];
                    mileage_digits3[0] = mileage_digits5[2];
                    mileage_digits3[1] = mileage_digits5[3];
                    mileage_digits3[2] = mileage_digits5[4];
                    use_soc_digit_view = true;
                    show_odo_icon = true;
                } else {
                    uint32_t trip_km = (App_ODO_GetTrip01km() / 10UL) % 1000UL;
                    mileage_digits3[0] = (uint8_t)((trip_km / 100UL) % 10UL);
                    mileage_digits3[1] = (uint8_t)((trip_km / 10UL) % 10UL);
                    mileage_digits3[2] = (uint8_t)(trip_km % 10UL);
#if QS500_SOC_DIGIT_ENABLE
                    QS500_FormatSocPercentTo3Digits(yxt_soc_percent, soc_digits3);
                    use_soc_digit_view = true;
                    show_soc_label = true;
#else
                    use_soc_digit_view = false;
#endif
                }
            }
        } else {
            s_qs500_mileage_phase_started = false;
            s_qs500_mileage_phase_start_ms = sys_tick_1ms;
        }
    }

    if (s_qs500_odo_reset_anim_active) {
        use_mileage_view = true;
        show_km_icon = true;
        show_soc_label = false;
        show_odo_icon = true;
        show_voltage_set_u_char = false;
        if (s_qs500_odo_reset_anim_visible) {
            use_soc_digit_view = true;
            soc_digits3[0] = 8U;
            soc_digits3[1] = 8U;
            soc_digits3[2] = 8U;
            mileage_digits3[0] = 8U;
            mileage_digits3[1] = 8U;
            mileage_digits3[2] = 8U;
        } else {
            use_soc_digit_view = false;
            soc_digits3[0] = QS500_DIGIT_BLANK;
            soc_digits3[1] = QS500_DIGIT_BLANK;
            soc_digits3[2] = QS500_DIGIT_BLANK;
            mileage_digits3[0] = QS500_DIGIT_BLANK;
            mileage_digits3[1] = QS500_DIGIT_BLANK;
            mileage_digits3[2] = QS500_DIGIT_BLANK;
        }
    }
#endif

    uint8_t speed = current_speed;
#if QS500_NY8_FRAME_DEBUG_ENABLE
    static uint32_t s_ny8_dbg_last_ms = 0U;
    static uint8_t s_ny8_dbg_speed = 0U;
    uint8_t speed_dbg_raw = 0U;

    /* NY8 调试：速度两位显示可切换的解码状态量。 */
#if (QS500_NY8_FRAME_DEBUG_VIEW == 0U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetLatestFrame();
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 1U)
    speed_dbg_raw = (uint8_t)(Drv_NY8_Lamp_Debug_GetRxState() * 10U + (Drv_NY8_Lamp_Debug_GetStableCount() % 10U));
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 2U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetSyncLowOkCount();
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 3U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetSyncHighOkCount();
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 4U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetFrameOkCount();
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 5U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetBitErrCount();
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 6U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetLastLowTicks();
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 7U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetLastHighTicks();
#elif (QS500_NY8_FRAME_DEBUG_VIEW == 8U)
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetPinLevel();
#else
    speed_dbg_raw = Drv_NY8_Lamp_Debug_GetEdgeCount();
#endif
    if ((sys_tick_1ms - s_ny8_dbg_last_ms) >= QS500_NY8_FRAME_DEBUG_STEP_MS) {
        s_ny8_dbg_speed = speed_dbg_raw;
        s_ny8_dbg_last_ms = sys_tick_1ms;
    }
    speed = s_ny8_dbg_speed;
    if (speed > 99U) speed = 99U;
#endif
    uint8_t speed_tens = speed / 10U;
    uint8_t speed_ones = speed % 10U;
    uint16_t u4_da = 0U, u4_db = 0U, u4_dc = 0U;
    uint16_t u2_da = 0U, u2_db = 0U, u2_dc = 0U;
    uint16_t u7_da = 0U, u7_db = 0U, u7_dc = 0U;

    /* READY 显示条件（放宽）：
     * 1) 当前速度为 0；
     * 2) 未命中 YXT 故障位（电机/控制器/刹车/转把）；
     * 3) YXT 欠压位为 0。
     */
    {
        bool ready_on = (speed == 0U) &&
                        (!yxt_motor_fault) &&
                        (!yxt_controller_fault) &&
                        (!yxt_brake_fault) &&
                        (!yxt_throttle_fault) &&
                        (!yxt_under_vol);
        if (ready_on) {
            u4_da |= (QS500_DA_READY_1 | QS500_DA_READY_2);
        }
    }

    /* NY8 灯测状态（左/右转、示廓、雾灯、大灯）。
     * QS500 的灯光状态来自 NY8 DAT 线，不走本文件后面的 ADC 自动大灯逻辑。
     * 转向灯需要本任务按时间片做闪烁；其它灯光按 NY8 解码结果常亮/熄灭。
     */
    if (g_ny8_lamp_data.valid) {
        bool has_turn_cmd = (g_ny8_lamp_data.left_turn || g_ny8_lamp_data.right_turn);
        bool turn_visible = true;
        s_is_lamp_on = g_ny8_lamp_data.headlight;

        /* 转向灯闪烁采用不对称亮/灭时间：亮 UI_TURN_BLINK_ON_MS，灭 UI_TURN_BLINK_OFF_MS。 */
        if (has_turn_cmd) {
            uint32_t now_ms = sys_tick_1ms;
            uint32_t phase_ms = s_turn_blink_on ? UI_TURN_BLINK_ON_MS : UI_TURN_BLINK_OFF_MS;
            if ((now_ms - s_turn_blink_last_ms) >= phase_ms) {
                s_turn_blink_on = !s_turn_blink_on;
                s_turn_blink_last_ms = now_ms;
            }
            turn_visible = s_turn_blink_on;
        } else {
            /* 没有转向命令时复位闪烁相位，下一次转向从亮相位开始。 */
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
        /* NY8 数据无效时不显示灯光输入，避免离线数据残留在 UI 上。 */
        s_is_lamp_on = false;
        s_turn_blink_on = true;
        s_turn_blink_last_ms = sys_tick_1ms;
    }

    /* 大灯图标：只反映 s_is_lamp_on，QS500 下该状态由 NY8 headlight 位维护。 */
    if (s_is_lamp_on) {
        u4_da |= QS500_DA_HEADLIGHT;
    }

    /* TCS 图标：直接来自一线通协议状态位（DATA3.D2 语义改为 TCS）。 */
    if (yxt_tcs) {
        u4_dc |= QS500_DC_TCS;
    }

    /* 挡位图标与挡位 8 显示：
     * 1) R 档有效时优先显示字母 R；
     * 2) 否则按 gear=1~9 显示数字，超过 9 时限幅到 9；
     * 3) 当 R 与 1~9 都无效时，默认显示 0。
     */
    {
        uint8_t gear = yxt_gear;
        uint8_t gear_digit = 0U;
        u4_da |= QS500_DA_GEAR_ICON;
        if (yxt_reverse) {
            u4_da |= QS500_G8_CHAR_R;
        } else {
            if (gear > 9U) gear = 9U;
            if (gear >= 1U) {
                gear_digit = gear;
            }
            u4_da |= QS500_GEAR_DIGIT_MASK[gear_digit];
        }
    }

    /* 速度区显示规则：
     * 1) P 档：十位熄灭，仅在个位显示字母 P；
     * 2) 其它：DB=十位，DC=个位。
     */
    {
        bool show_parking_char = yxt_parking;
#if QS500_NY8_FRAME_DEBUG_ENABLE
        show_parking_char = false;
#endif
        if (show_parking_char) {
            u4_dc |= QS500_SPD_CHAR_P;
        } else {
            u4_db |= QS500_SPD_DIGIT_MASK[speed_tens];
            u4_dc |= QS500_SPD_DIGIT_MASK[speed_ones];
        }
    }

    /* LED1 页固定功能位 */
    /* 速度单位 KM/H 常亮，作为正常速度显示的固定图标。 */
    u4_dc |= QS500_DC_KMH;

    /* 欠压灯：
     * 1) 一线通欠压状态仍直接点亮；
     * 2) QS500 使用 ADC 电量格时，一格电量常亮欠压灯；
     * 3) 低于最低格时，欠压灯和第一格按同一节拍同步闪烁。
     */
    {
        bool uv_icon_on = yxt_under_vol;
        bool low_blink_on = ((ui_blink_cnt % 20U) < 10U);

        if (!s_boot_display_active) {
            if ((display_soc == UI_SOC_10_14_OIL_ON) || (display_soc == UI_SOC_15_20_ONE_BAR)) {
                uv_icon_on = true;
            } else if ((display_soc == UI_SOC_LT10_BLINK) && low_blink_on) {
                uv_icon_on = true;
            }
        }

        if (uv_icon_on) {
            u2_da |= QS500_DA_UV_ICON;
        }
    }

    /* LED2 电池框 + SOC 字样 */
    u2_da |= QS500_DA_BATT_FRAME_MASK;
    u2_db |= QS500_DB_BATT_FRAME_MASK;
#if !QS500_VOLTAGE_DIGIT_TEST_ENABLE
    if (show_soc_label) {
        u2_da |= QS500_DA_SOC_LABEL;
    }
#endif

    /* 电量格 1~5。
     * 这里刻意使用 case 贯穿：高电量档会顺带点亮低电量格，形成从低到高的连续电池条。
     * 低于 10% 时第一格闪烁；10%~14% 和 15%~20% 都至少常亮第一格。
     */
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

    /* NFC 指示：仅在启用 WS1850 NFC 时点亮；关闭 NFC 功能后不再控制该灯位。 */
#if FEATURE_QS500_NFC_WS1850
    if (App_NFC_IsCardMatched()) {
        u2_db |= QS500_DB_NFC_ICON;
    }
#endif

    /* SOC/里程数码区：
     * - 电压调试模式：显示电池电压四位（10mV单位）；
     * - 正常模式：按原业务显示 SOC 与 ODO/TRIP。
     */
#if QS500_VOLTAGE_DIGIT_TEST_ENABLE
    {
        uint16_t bat_voltage_10mv = bsp_adc_get_battery_voltage_10mv();
        QS500_ApplyVoltage2DigitsToOdo(bat_voltage_10mv, &u7_da, &u7_db);
    }
#else
    /* SOC 数码：仅在里程阶段显示，避免影响上电自检/开机动画视觉。 */
    if (use_soc_digit_view) {
        QS500_ApplySoc3DigitsToU2(soc_digits3, &u2_dc);
    }

    /* LED3: KM 里程单位和各类故障灯。故障位直接来自一线通解析结果。 */
    if (use_mileage_view) {
        /* 里程阶段在 U7 的三位区显示 ODO/TRIP。
         * ODO 预览阶段点亮 ODO 指示；切换到 TRIP 常显后熄灭 ODO 指示。
         */
        QS500_ApplyMileage3DigitsToU7(mileage_digits3[0], mileage_digits3[1], mileage_digits3[2], &u7_da, &u7_db);
        if (show_voltage_set_u_char) {
            u7_db |= QS500_MILE_ONES_CHAR_U_DB;
        }
        if (show_odo_icon) {
            u7_db |= QS500_DB_ODO_ICON;
        }
    }

    if (show_km_icon) {
        u7_db |= QS500_DB_KM_ICON;
    }
#endif
    u7_dc |= QS500_DC_LOGO_MASK;
    if (yxt_motor_fault) {
        u7_dc |= QS500_DC_MOTOR_FAULT;
    }
    if (yxt_controller_fault) {
        u7_dc |= QS500_DC_CTRL_FAULT;
    }
    if (yxt_brake_fault) {
        u7_dc |= QS500_DC_BRAKE_FAULT;
    }
    if (yxt_throttle_fault) {
        u7_dc |= QS500_DC_THROTTLE_FAULT;
    }

    /* 9. 写入 QS500 扫描缓存。
     * 到这里本轮显示内容已经完整生成，Task_DisplayUpdate() 会在 4ms 周期内轮流输出这些缓存。
     */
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
    /* 调试显示模式：显示光敏/电压 ADC 值，便于调自动大灯阈值。 */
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
    /* 正常显示模式：两位速度分别查十位/个位段码表。 */
    uint16_t tens_mask = TENS_DIGIT_TABLE[current_speed / 10];
    uint16_t units_mask = UNITS_DIGIT_TABLE[current_speed % 10];
#endif

    /* 4. 将位图写入显示缓存。
     * 当前硬件定义中，g_display_buffer[0] 和 [1] 负责数字显示。
     */
    g_display_buffer[0] = tens_mask | units_mask;
    g_display_buffer[1] = tens_mask | units_mask;

    /* --- 第二部分：电量与图标显示 (DC 组) --- */
    uint16_t icon_buffer = ICON_KMH;
    
    /* 使用静态变量作为简单闪烁计时器；任务周期约 50ms，20 次约 1s。 */
    static uint8_t ui_blink_cnt = 0;
    ui_blink_cnt++;

    /* 根据动画后的 SOC 显示状态点亮电量格。
     * UI_SOC_LT10_BLINK 状态下，第一格需要和油壶灯一起闪烁，所以这里先不常亮第一格。
     */
    /* 与 QS500 相同，这里的 case 贯穿是有意的：高电量档自动包含所有低电量格。 */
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

    /* 动画期间不显示真实低电闪烁，避免满格动画和低电警告同时出现造成观感混乱。 */
    if (!s_boot_display_active) {
        if (display_soc == UI_SOC_10_14_OIL_ON) {
            icon_buffer |= ICON_OIL_CAN;
        } else if ((display_soc == UI_SOC_LT10_BLINK) && ((ui_blink_cnt % 20U) < 10U)) {
            icon_buffer |= (BATT_BAR1 | ICON_OIL_CAN);
        }
    }

    /* P 档图标逻辑预留：当前硬件宏未定义独立 P 档图标，因此暂不写入 icon_buffer。 */
    if (g_yxt_data.is_parking) {
    }

    if (s_is_lamp_on) {
        icon_buffer |= ICON_HEADLIGHT;
    }

    /* 将最终生成的图标位图存入 DC 扫描组。 */
    g_display_buffer[2] = icon_buffer;
#endif
}

/**
 * @brief 物理扫描刷新 (由调度器 4ms 调用一次)
 * @note 高频任务，只负责把 App_UI_Logic_Task() 生成的缓存输出到 SM16306 和扫描组选通。
 *       本任务不要计算复杂业务逻辑，否则会拉长扫描周期并影响显示稳定性。
 *
 * 执行模型：
 * 1. 未初始化时先初始化并保持扫描组关闭；
 * 2. GPIO 扫描目标：关闭全部 COM -> 写当前组段码 -> 打开当前 COM；
 * 3. QS500 目标：通过 U7 的 DA/DB/DC 选择位完成组扫描，必要时先发消隐帧；
 * 4. 每次调用只刷新一组，三次调用完成一轮完整显示刷新。
 */
void Task_DisplayUpdate(void) {
    /* 高频扫描任务可能先被调度，因此这里也做懒初始化。
     * 未就绪时先关闭全部扫描组，防止随机缓存导致灯段误亮。
     */
    if (!s_ui_is_inited) {
        App_UI_Init();
#if FEATURE_GPIO_SCAN
        std_gpio_set_pin(GPIO_SCAN_PORT, GPIO_SCAN_A_PIN | GPIO_SCAN_B_PIN | GPIO_SCAN_C_PIN);
#endif
        return;
    }

#if FEATURE_GPIO_SCAN
    static uint8_t idx = 0;
    /* 切换扫描组前先关闭全部 COM，避免上一组数据在换组瞬间形成残影。 */
    std_gpio_set_pin(GPIO_SCAN_PORT, GPIO_SCAN_A_PIN | GPIO_SCAN_B_PIN | GPIO_SCAN_C_PIN);

    /* 将当前扫描组的段码送入 SM16306。 */
    Drv_SM16306_Write(g_display_buffer[idx]);

    /* 数据稳定后再打开当前组的 COM 端，实现分时点亮。 */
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
     * 这里每一轮只选通 DA/DB/DC 中的一组，三组轮转完成一次完整刷新。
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

    /* U7 基础数据（不含 DA/DB/DC 组选通信号）。
     * 先清掉扫描选择位，再按当前 idx 叠加目标组选通信号。
     */
    uint16_t u7_base = (uint16_t)(g_qs500_scan_u7[idx] & (uint16_t)(~QS500_SCAN_SEL_MASK));

#if FEATURE_QS500_SCAN_BLANKING
    /* 先发送全组关闭帧，消除切组残影。 */
    Drv_SM16306_WriteChain3(u4_data, u2_data, u7_base);
#endif

    /* 再发送目标组选通帧：U4/U2/U7 业务数据 + 当前扫描组选择位。 */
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
 * @note 建议调度周期：50ms - 100ms。该任务只维护大灯输出和大灯图标状态，
 *       正常显示缓存仍由 App_UI_Logic_Task() 统一生成。
 *
 * 启用自动大灯时：
 * 1. 读取滤波后的光敏 ADC 电压；
 * 2. 低于开灯阈值立即开灯；
 * 3. 高于关灯阈值后启动延时，持续满足条件才关灯；
 * 4. 条件回落时取消关灯延时。
 *
 * 未启用自动大灯时：
 * - QS500 大灯状态来自 NY8 灯测，不在本任务中改写；
 * - 其它目标确保输出关闭，并同步清除 UI 大灯图标状态。
 */
void App_Headlight_Control_Task(void) {
#if !(FEATURE_HEADLIGHT_CONTROL && FEATURE_LIGHT_SENSOR_ADC)
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_NY8_LAMP
    /* QS500：大灯来源改为 NY8 DAT，上层不再从 ADC 链路改写该状态。 */
    return;
#else
    /* 未启用自动大灯时，确保硬件大灯输出关闭，并同步清除 UI 图标状态。 */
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
    /* 自动大灯模式：
     * 光敏/电压 ADC 值低于开灯阈值时立即开灯；
     * 高于关灯阈值后需要持续 HEADLIGHT_OFF_DELAY_MS 才关灯，避免短暂光照变化导致闪烁。
     */
    uint32_t v_light = bsp_adc_get_filtered_voltage();
    uint32_t current_time = sys_tick_1ms;

    if (!s_is_lamp_on) {
        /* 如果灯是关的，电压低于开灯阈值则立即开灯。 */
        if (v_light < HEADLIGHT_ON_THRESHOLD_MV) {
            std_gpio_set_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN);
            s_is_lamp_on = true;
            s_is_lamp_off_pending = false;
#if !defined(PROJECT_TARGET_QS500)
            g_display_buffer[2] |= ICON_HEADLIGHT;
#endif
        }
    } 
    else {
        /* 如果灯是开的，电压高于关灯阈值持续一段时间才关灯。 */
        if (v_light > HEADLIGHT_OFF_THRESHOLD_MV) {
            if (!s_is_lamp_off_pending) {
                /* 第一次满足关灯条件时只记录起点，不立刻关灯。 */
                s_lamp_off_start_ms = current_time;
                s_is_lamp_off_pending = true;
            } else if ((current_time - s_lamp_off_start_ms) >= HEADLIGHT_OFF_DELAY_MS) {
                std_gpio_reset_pin(GPIO_HEADLIGHT_PORT, GPIO_HEADLIGHT_PIN);
                s_is_lamp_on = false;
                s_is_lamp_off_pending = false;
#if !defined(PROJECT_TARGET_QS500)
                g_display_buffer[2] &= (uint16_t)(~ICON_HEADLIGHT);
#endif
            }
        } else {
            /* 光照条件又回到开灯区间，取消关灯倒计时。 */
            s_is_lamp_off_pending = false;
        }
    }
#endif
}
