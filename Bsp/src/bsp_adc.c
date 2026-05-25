/**
 * @file bsp_adc.c
 * @brief BSP ADC 采样与电池电量换算。
 * @note 非 QS500 路径主要用于光敏/电压采样；QS500 路径通过 ADC 采样电池分压，
 *       结合 VBGR 反算 VDD，并按目标板阈值映射为 UI 可显示的 SOC 档位。
 */
#include "bsp_adc.h"
#include "bsp_gpio.h"
#include <stdbool.h>

/* 校准相关宏定义，移植自原厂 demo。 */
#define CALFACT_MAX                            (31)
#define CALFACT_MIN                            (-31)
#define ADC_CALFACT_SYMBOL                     (ADC_CALFACT_CALFACT_5)
#define ADC_COMPENSATION_VALUE                 (*(int32_t *)(0x1FFF03CC))

/* TIM3 旧链路触发参数：用于非 QS500 模式下周期触发 ADC。 */
#define TIM_PSC_VALUE                          (12U)   /* 2^12 分频，计数时钟 11.7K */
#define TIM_ARR_VALUE                          (234U)  /* 约 20ms */

/* 旧链路常量：固定 VDDA 估算，仅用于非 QS500-SOC 模式。 */
#define VREF_ADC_VDDA_VOLTAGE                  (5000U)
/* 一阶低通滤波系数，值越大响应越慢、显示越稳。 */
#define ADC_FILTER_ALPHA                       (8U)

#ifndef FEATURE_QS500_SOC_FROM_ADC
#define FEATURE_QS500_SOC_FROM_ADC             (0U)
#endif

#ifndef C_BAT_ADC_DIV
#define C_BAT_ADC_DIV                          (23U)
#endif
#ifndef C_BAT_ADC_CAL_DEN
#define C_BAT_ADC_CAL_DEN                      (40960U)
#endif
#ifndef C_AUTO_VOL_RANGE
#define C_AUTO_VOL_RANGE                       (0U)
#endif
#ifndef C_AUTO_VOL_48V_MAX
#define C_AUTO_VOL_48V_MAX                     (5600U)
#endif
#ifndef C_AUTO_VOL_72V_MIN
#define C_AUTO_VOL_72V_MIN                     (6200U)
#endif
#ifndef C_BAT_DEFAULT_SET
#define C_BAT_DEFAULT_SET                      (1U)
#endif
#ifndef C_BAT_LEVEL_DEBOUNCE_COUNT
#define C_BAT_LEVEL_DEBOUNCE_COUNT             (30U)
#endif
#ifndef FEATURE_QS500_DYQH_FORCE_60V
#define FEATURE_QS500_DYQH_FORCE_60V           (0U)
#endif
#ifndef FEATURE_QS500_DYQH_LOW_USE_AUTO_RANGE
#define FEATURE_QS500_DYQH_LOW_USE_AUTO_RANGE  (0U)
#endif
#ifndef C_DYQH_LOW_DEFAULT_SET
#define C_DYQH_LOW_DEFAULT_SET                 (2U)
#endif
#ifndef DYQH_ACTIVE_HIGH
#define DYQH_ACTIVE_HIGH                       (1U)
#endif
#ifndef C_BAT_LOW_SPLIT_DELTA_10MV
#define C_BAT_LOW_SPLIT_DELTA_10MV             (15U)
#endif

#if C_AUTO_VOL_RANGE && (!defined(PROJECT_TARGET_QS500) || FEATURE_QS500_DYQH_LOW_USE_AUTO_RANGE)
#define BSP_ADC_AUTO_RANGE_STATE_ENABLE        (1U)
#else
#define BSP_ADC_AUTO_RANGE_STATE_ENABLE        (0U)
#endif

/* 不同电池系统的电量分档阈值，单位 10mV。 */
#ifndef C_BAT_48V_0
#define C_BAT_48V_0                            (4600U)
#endif
#ifndef C_BAT_48V_1
#define C_BAT_48V_1                            (4650U)
#define C_BAT_48V_2                            (4800U)
#define C_BAT_48V_3                            (5000U)
#define C_BAT_48V_4                            (5200U)
#endif
#ifndef C_BAT_60V_0
#define C_BAT_60V_0                            (5800U)
#endif
#ifndef C_BAT_60V_1
#define C_BAT_60V_1                            (5850U)
#define C_BAT_60V_2                            (6100U)
#define C_BAT_60V_3                            (6350U)
#define C_BAT_60V_4                            (6600U)
#endif
#ifndef C_BAT_72V_0
#define C_BAT_72V_0                            (7000U)
#endif
#ifndef C_BAT_72V_1
#define C_BAT_72V_1                            (7050U)
#define C_BAT_72V_2                            (7340U)
#define C_BAT_72V_3                            (7670U)
#define C_BAT_72V_4                            (8000U)
#endif

/* 对外返回的滤波后 ADC 引脚电压，单位 mV。 */
static uint32_t s_v_photo_filtered = 0U;

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
/* QS500 电池 ADC 原始采样滑动窗口，16 点平均。 */
static uint16_t s_bat_adc_hist[16] = {0};
/* QS500 电池电压滑动窗口，10 点平均，单位 10mV。 */
static uint16_t s_bat_vol_hist[10] = {0};
/* ADC 原始采样窗口是否已填充初值。 */
static bool s_bat_adc_inited = false;
/* 电量档位状态是否已完成首次初始化。 */
static bool s_bat_level_inited = false;
/* 当前滤波后的电池总电压，单位 10mV。 */
static uint16_t s_bat_voltage_10mv = 0U;
/* 当前电池系统档位：0=48V，1=60V，2=72V。 */
static uint8_t s_bat_set = (uint8_t)C_BAT_DEFAULT_SET;   /* 0=48V,1=60V,2=72V */
/* 当前稳定后的电池电量档位，范围 0..5。 */
static uint8_t s_bat_state = 0U;                          /* 0..5 */
/* 本轮根据电压立即计算出的候选电量档位。 */
static uint8_t s_bat_buf = 0U;
/* 电量档位变更防抖计数，避免电压在阈值附近来回跳格。 */
static uint8_t s_bat_debounce = 0U;
#if BSP_ADC_AUTO_RANGE_STATE_ENABLE
/* 自动电压档位识别状态：仅在上电初期未锁定前参与更新。 */
static uint8_t s_auto_range_cnt = 0U;
static uint8_t s_auto_range_done = 0U;
/* DYQH 强制状态上一次采样值，用于检测“高->低”切换并恢复自适应判档。 */
static bool s_dyqh_force_last = false;
#endif

/**
 * @brief 读取 DYQH 强制档位输入状态。
 * @retval true  DYQH 命中强制条件（当前强制 60V 档）。
 * @retval false DYQH 未命中，维持原电压自适应逻辑。
 */
static bool BSP_ADC_IsDyqhForce60V(void)
{
#if FEATURE_QS500_DYQH_FORCE_60V
    bool pin_level = std_gpio_get_input_pin(GPIO_DYQH_PORT, GPIO_DYQH_PIN);
#if DYQH_ACTIVE_HIGH
    return pin_level;
#else
    return (!pin_level);
#endif
#else
    return false;
#endif
}

/**
 * @brief 同步读取指定 ADC 通道原始值。
 * @param channel ADC 通道号。
 * @param is_vbgr 是否读取内部 VBGR 通道。
 * @retval uint16_t ADC 原始采样值。
 * @note QS500 SOC 路径使用软件触发单次转换，因此每次读取前后显式开关固定序列通道。
 */
static uint16_t BSP_ADC_ReadChannelRaw(uint32_t channel, bool is_vbgr)
{
    while (std_adc_get_conversion_status()) { ; }
    std_adc_clear_flag(ADC_FLAG_ALL);

    /* 读取内部 VBGR 前需要先打开内部通道，并等待通道稳定。 */
    if (is_vbgr) {
        std_adc_internal_channel_vbgr_enable();
        std_delayus(ADC_VBGR_CHANNEL_DELAY);
    }

    /* 固定序列中只打开当前通道，避免其它通道影响本次软件触发结果。 */
    std_adc_fix_sequence_channel_enable(channel);
    std_adc_start_conversion();
    while (std_adc_get_flag(ADC_FLAG_EOC) == 0U) { ; }

    uint16_t sample = std_adc_get_conversion_value();
    std_adc_clear_flag(ADC_FLAG_EOC);
    if (std_adc_get_flag(ADC_FLAG_EOS) != 0U) {
        std_adc_clear_flag(ADC_FLAG_EOS);
    }
    std_adc_fix_sequence_channel_disable(channel);

    if (is_vbgr) {
        std_adc_internal_channel_vbgr_disable();
    }

    return sample;
}

/**
 * @brief 通过内部 VBGR 通道反算当前 VDDA。
 * @retval uint32_t 当前 VDDA，单位 mV。
 * @note 连续读取 4 次后取平均，用于降低单次采样噪声对电池电压换算的影响。
 */
static uint32_t BSP_ADC_ReadVddMv(void)
{
    uint32_t vref_mv = 0U;
    for (uint8_t i = 0U; i < 4U; i++) {
        uint16_t vbgr_sample = BSP_ADC_ReadChannelRaw(ADC_CHANNEL_VBGR, true);
        if (vbgr_sample != 0U) {
            vref_mv += std_adc_calc_vref_voltage(vbgr_sample);
        }
    }
    return (vref_mv >> 2);
}

/**
 * @brief 获取指定电池系统的电量分档阈值。
 * @param bat_set 电池系统档位：0=48V，1=60V，2=72V。
 * @param t0 第零档阈值输出，单位 10mV。
 * @param t1 第一档阈值输出，单位 10mV。
 * @param t2 第二档阈值输出，单位 10mV。
 * @param t3 第三档阈值输出，单位 10mV。
 * @param t4 第四档阈值输出，单位 10mV。
 */
static void BSP_ADC_GetBatteryThresholds(uint8_t bat_set, uint16_t *t0, uint16_t *t1, uint16_t *t2, uint16_t *t3, uint16_t *t4)
{
    if (bat_set == 0U) {
        *t0 = C_BAT_48V_0; *t1 = C_BAT_48V_1; *t2 = C_BAT_48V_2; *t3 = C_BAT_48V_3; *t4 = C_BAT_48V_4;
    } else if (bat_set == 2U) {
        *t0 = C_BAT_72V_0; *t1 = C_BAT_72V_1; *t2 = C_BAT_72V_2; *t3 = C_BAT_72V_3; *t4 = C_BAT_72V_4;
    } else {
        *t0 = C_BAT_60V_0; *t1 = C_BAT_60V_1; *t2 = C_BAT_60V_2; *t3 = C_BAT_60V_3; *t4 = C_BAT_60V_4;
    }
}

/**
 * @brief 按当前电池系统阈值计算电量档位。
 * @param bat_set 电池系统档位：0=48V，1=60V，2=72V。
 * @param bat_voltage_10mv 当前电池电压，单位 10mV。
 * @retval uint8_t 电量档位 0..5。
 */
static uint8_t BSP_ADC_CalcBatteryLevelByVoltage(uint8_t bat_set, uint16_t bat_voltage_10mv)
{
    uint16_t t0, t1, t2, t3, t4;
    BSP_ADC_GetBatteryThresholds(bat_set, &t0, &t1, &t2, &t3, &t4);

    if (bat_voltage_10mv < t0) {
        return 0U;
    } else if (bat_voltage_10mv < t1) {
        return 1U;
    } else if (bat_voltage_10mv < t2) {
        return 2U;
    } else if (bat_voltage_10mv < t3) {
        return 3U;
    } else if (bat_voltage_10mv < t4) {
        return 4U;
    } else {
        return 5U;
    }
}

/**
 * @brief 根据滤波后的电池电压更新稳定电量档位。
 * @note 先按阈值得到候选档位 s_bat_buf，再通过防抖计数让 s_bat_state 每次只移动一档。
 *       这样电池电压在阈值附近波动时，UI 电量格不会频繁跳变。
 */
static void BSP_ADC_BatteryLevelHandle(void)
{
    /* 先按当前电池系统阈值计算候选档位：0 最低，5 最高。 */
    s_bat_buf = BSP_ADC_CalcBatteryLevelByVoltage(s_bat_set, s_bat_voltage_10mv);

    /* 第一次计算直接建立稳定状态，避免上电后从 0 档慢慢爬升。 */
    if (!s_bat_level_inited) {
        s_bat_level_inited = true;
        s_bat_debounce = 0U;
        s_bat_state = s_bat_buf;
        return;
    }

    /* 候选档位与稳定档位不一致时开始计数，连续超过阈值才允许变化。 */
    if (s_bat_buf != s_bat_state) {
        s_bat_debounce++;
        if (s_bat_debounce > C_BAT_LEVEL_DEBOUNCE_COUNT) {
            s_bat_debounce = 0U;
            if (s_bat_state > s_bat_buf) {
                s_bat_state--;
            } else {
                s_bat_state++;
            }
        }
    } else {
        s_bat_debounce = 0U;
    }
}

/**
 * @brief 立即采样并更新电池电压/档位/电量等级（自检快速路径）。
 * @note 仅用于上电灯光自检阶段，目的是让电量格快速显示真实状态；
 *       退出自检后仍由 100ms 周期任务继续平滑维护。
 */
void bsp_adc_battery_force_update_fast(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    uint32_t adc_sum = 0U;
    uint16_t adc_avg = 0U;
    uint32_t vdd_mv = 0U;
    uint16_t vol_raw_10mv = 0U;

    /* 快速路径做 4 点平均，兼顾速度与抑制偶发噪声。 */
    for (uint8_t i = 0U; i < 4U; i++) {
        adc_sum += BSP_ADC_ReadChannelRaw(ADC_LIGHT_CH, false);
    }
    adc_avg = (uint16_t)(adc_sum >> 2);
    vdd_mv = BSP_ADC_ReadVddMv();
    vol_raw_10mv = (uint16_t)((vdd_mv * adc_avg * C_BAT_ADC_DIV) / C_BAT_ADC_CAL_DEN);

    s_bat_voltage_10mv = vol_raw_10mv;

    /* 回填历史窗口，避免后续 100ms 任务第一次运行时把刚得到的真实值冲掉。 */
    for (uint8_t i = 0U; i < 16U; i++) {
        s_bat_adc_hist[i] = adc_avg;
    }
    for (uint8_t i = 0U; i < 10U; i++) {
        s_bat_vol_hist[i] = vol_raw_10mv;
    }
    s_bat_adc_inited = true;

    if (BSP_ADC_IsDyqhForce60V()) {
        /* DYQH 为高时，直接按 60V 档位处理。 */
        s_bat_set = 1U;
#if BSP_ADC_AUTO_RANGE_STATE_ENABLE
        s_auto_range_done = 1U;
        s_auto_range_cnt = 30U;
#endif
    } else {
#if FEATURE_QS500_DYQH_LOW_USE_AUTO_RANGE
    #if BSP_ADC_AUTO_RANGE_STATE_ENABLE
        if (s_bat_voltage_10mv >= C_AUTO_VOL_72V_MIN) {
            s_bat_set = 2U;
        } else if (s_bat_voltage_10mv <= C_AUTO_VOL_48V_MAX) {
            s_bat_set = 0U;
        } else {
            s_bat_set = 1U;
        }
        s_auto_range_done = 1U;
        s_auto_range_cnt = 30U;
    #else
        s_bat_set = (uint8_t)C_BAT_DEFAULT_SET;
        if (s_bat_set > 2U) {
            s_bat_set = 1U;
        }
    #endif
#else
        /* DYQH 低电平默认固定档位（当前需求为 72V）。 */
        s_bat_set = (uint8_t)C_DYQH_LOW_DEFAULT_SET;
        if (s_bat_set > 2U) {
            s_bat_set = 2U;
        }
#if BSP_ADC_AUTO_RANGE_STATE_ENABLE
        /* 保持自动判档状态机锁定，避免后台判档覆盖固定策略。 */
        s_auto_range_done = 1U;
        s_auto_range_cnt = 30U;
#endif
#endif
    }

    s_bat_state = BSP_ADC_CalcBatteryLevelByVoltage(s_bat_set, s_bat_voltage_10mv);
    s_bat_buf = s_bat_state;
    s_bat_debounce = 0U;
    s_bat_level_inited = true;
#endif
}
#endif

/**
 * @brief 获取滤波后的 ADC 引脚电压。
 * @retval uint32_t 滤波后的电压，单位 mV。
 * @note QS500 SOC 模式下按软件触发即时采样；旧链路下读取 TIM3 触发后的转换结果。
 */
uint32_t bsp_adc_get_filtered_voltage(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    /* QS500：先读外部分压通道，再用 VBGR 反算出的 VDD 将原始值换算为引脚电压。 */
    uint16_t raw = BSP_ADC_ReadChannelRaw(ADC_LIGHT_CH, false);
    uint32_t vdd_mv = BSP_ADC_ReadVddMv();
    uint32_t pin_mv = (vdd_mv * raw) / ADC_CONVER_SCALE;

    if (s_v_photo_filtered == 0U) {
        s_v_photo_filtered = pin_mv;
    } else {
        s_v_photo_filtered = (pin_mv + (s_v_photo_filtered * (ADC_FILTER_ALPHA - 1U))) / ADC_FILTER_ALPHA;
    }
    return s_v_photo_filtered;
#else
    /* 旧链路：ADC 由 TIM3 周期触发，这里只在 EOC 置位时取走最新结果并做低通滤波。 */
    if (std_adc_get_flag(ADC_FLAG_EOC) != 0U) {
        uint32_t raw_val = std_adc_get_conversion_value() * VREF_ADC_VDDA_VOLTAGE / ADC_CONVER_SCALE;
        std_adc_clear_flag(ADC_FLAG_EOC);

        if (s_v_photo_filtered == 0U) {
            s_v_photo_filtered = raw_val;
        } else {
            s_v_photo_filtered = (raw_val + (s_v_photo_filtered * (ADC_FILTER_ALPHA - 1U))) / ADC_FILTER_ALPHA;
        }
    }

    if (std_adc_get_flag(ADC_FLAG_EOS) != 0U) {
        std_adc_clear_flag(ADC_FLAG_EOS);
    }
    return s_v_photo_filtered;
#endif
}

/**
 * @brief QS500 电池电量 100ms 周期更新任务。
 * @note 该任务完成四件事：
 *       1) 采集并平均 16 次 ADC 原始值；
 *       2) 通过 VBGR 反算 VDD 后换算电池总电压；
 *       3) 对电池总电压做 10 点滑动平均；
 *       4) 自动识别 48V/60V/72V 档位并更新防抖后的电量等级。
 */
void bsp_adc_battery_update_100ms(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    uint32_t adc_sum = 0U;
    uint32_t vol_sum = 0U;
    bool dyqh_force_60v = BSP_ADC_IsDyqhForce60V();

    /* 原始 ADC 滑动窗口：最新样本放在 0 号位，其余样本后移。 */
    for (uint8_t i = 15U; i > 0U; i--) {
        s_bat_adc_hist[i] = s_bat_adc_hist[i - 1U];
    }
    s_bat_adc_hist[0] = BSP_ADC_ReadChannelRaw(ADC_LIGHT_CH, false);

    /* 首次运行时填满历史窗口，避免上电初期平均值被 0 拉低。 */
    if (!s_bat_adc_inited) {
        for (uint8_t i = 1U; i < 16U; i++) {
            s_bat_adc_hist[i] = s_bat_adc_hist[0];
        }
        for (uint8_t i = 0U; i < 10U; i++) {
            s_bat_vol_hist[i] = 0U;
        }
        s_bat_adc_inited = true;
    }

    /* 16 点平均后的 ADC 值用于电池电压换算。 */
    for (uint8_t i = 0U; i < 16U; i++) {
        adc_sum += s_bat_adc_hist[i];
    }
    uint32_t adc_single = (adc_sum >> 4);
    uint32_t vdd_mv = BSP_ADC_ReadVddMv();
    uint32_t vol_raw_10mv = (vdd_mv * adc_single * C_BAT_ADC_DIV) / C_BAT_ADC_CAL_DEN;

    /* 电池总电压再做 10 点平均，进一步平滑负载波动。 */
    for (uint8_t i = 9U; i > 0U; i--) {
        s_bat_vol_hist[i] = s_bat_vol_hist[i - 1U];
    }
    s_bat_vol_hist[0] = (uint16_t)vol_raw_10mv;
    for (uint8_t i = 0U; i < 10U; i++) {
        vol_sum += s_bat_vol_hist[i];
    }
    s_bat_voltage_10mv = (uint16_t)(vol_sum / 10U);

    if (dyqh_force_60v) {
        /* DYQH 为高时，电池系统档位固定为 60V。 */
        s_bat_set = 1U;
#if BSP_ADC_AUTO_RANGE_STATE_ENABLE
        s_auto_range_done = 1U;
        s_auto_range_cnt = 30U;
#endif
    } else {
#if FEATURE_QS500_DYQH_LOW_USE_AUTO_RANGE
#if BSP_ADC_AUTO_RANGE_STATE_ENABLE
        /* DYQH 从高切到低后，重新开启自动判档窗口。 */
        if (s_dyqh_force_last) {
            s_auto_range_done = 0U;
            s_auto_range_cnt = 0U;
        }
        /* 自动电压档位只在上电初期判断一次，等滤波窗口稳定后再确定 48/60/72V 系统。 */
        if (!s_auto_range_done) {
            s_auto_range_cnt++;
            if (s_auto_range_cnt >= 30U) {
                if (s_bat_voltage_10mv >= C_AUTO_VOL_72V_MIN) {
                    s_bat_set = 2U;
                } else if (s_bat_voltage_10mv <= C_AUTO_VOL_48V_MAX) {
                    s_bat_set = 0U;
                } else {
                    s_bat_set = 1U;
                }
                s_auto_range_done = 1U;
            }
        }
#else
        /* 自动判档预留开关打开但未启用自动识别宏时，回退到默认档位。 */
        s_bat_set = (uint8_t)C_BAT_DEFAULT_SET;
        if (s_bat_set > 2U) s_bat_set = 1U;
#endif
#else
        /* DYQH 低电平默认固定档位（当前需求为 72V）。 */
        s_bat_set = (uint8_t)C_DYQH_LOW_DEFAULT_SET;
        if (s_bat_set > 2U) s_bat_set = 2U;
#if BSP_ADC_AUTO_RANGE_STATE_ENABLE
        /* 固定档位模式下保持自动判档状态机锁定。 */
        s_auto_range_done = 1U;
        s_auto_range_cnt = 30U;
#endif
#endif
    }
#if BSP_ADC_AUTO_RANGE_STATE_ENABLE
    s_dyqh_force_last = dyqh_force_60v;
#endif

    /* 根据当前电压档位和滤波电压更新稳定电量等级。 */
    BSP_ADC_BatteryLevelHandle();
#endif
}

/**
 * @brief 获取 QS500 当前电池总电压。
 * @retval uint16_t 电池电压，单位 10mV；未启用 QS500 SOC 模式时返回 0。
 */
uint16_t bsp_adc_get_battery_voltage_10mv(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    return s_bat_voltage_10mv;
#else
    return 0U;
#endif
}

/**
 * @brief 获取当前电池系统档位。
 * @retval uint8_t 0=48V，1=60V，2=72V。
 */
uint8_t bsp_adc_get_battery_set(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    return s_bat_set;
#else
    return (uint8_t)C_BAT_DEFAULT_SET;
#endif
}

/**
 * @brief 获取当前稳定电量等级。
 * @retval uint8_t 电量等级 0..5；未启用 QS500 SOC 模式时返回 0。
 */
uint8_t bsp_adc_get_battery_level(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    return s_bat_state;
#else
    return 0U;
#endif
}

/**
 * @brief 获取 UI 使用的 QS500 SOC 显示状态。
 * @retval uint8_t UI_SOC_* 对应的 0..6 状态值。
 * @note 底层电量等级为 0..5，这里再细分最低档，使 UI 能区分低电闪烁和低电常亮。
 */
uint8_t bsp_adc_get_qs500_soc_state(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    if (s_bat_state == 0U) return 0U;
    if (s_bat_state == 1U) return 1U;
    if (s_bat_state == 2U) return 3U;
    if (s_bat_state == 3U) return 4U;
    if (s_bat_state == 4U) return 5U;
    return 6U;
#else
    return 0U;
#endif
}

/**
 * @brief 提升 ADC 校准系数的精度，移植自原厂 demo。
 * @note 先执行硬件校准，再结合芯片补偿值修正校准因子，并限制在硬件允许范围内。
 */
void BSP_ADC_Software_Calibrate(void)
{
    int32_t get_calfact = 0;

    std_adc_calibration_enable();
    while (std_adc_get_flag(ADC_FLAG_EOCAL) == 0U);

    std_adc_clear_flag(ADC_FLAG_ALL);

    get_calfact = std_adc_get_calibration_factor();
    if (get_calfact & ADC_CALFACT_SYMBOL) {
        get_calfact = get_calfact | 0xFFFFFFE0;
    }

    get_calfact = get_calfact - ADC_COMPENSATION_VALUE;
    if (get_calfact > CALFACT_MAX) {
        get_calfact = CALFACT_MAX;
    } else if (get_calfact < CALFACT_MIN) {
        get_calfact = CALFACT_MIN;
    }
    std_adc_calibration_factor_config(get_calfact);
}

/**
 * @brief ADC 初始化。
 * @note QS500 SOC 模式使用软件触发单次采样；旧链路使用 TIM3 TRGO 硬件触发周期采样。
 */
void BSP_ADC_Init(void)
{
    std_rcc_apb2_clk_enable(RCC_PERIPH_CLK_ADC);
    std_adc_clock_config(ADC_CK_DIV3);

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    /* QS500 电池电量链路：每次由上层主动触发采样，便于同时读取外部通道和内部 VBGR。 */
    std_adc_trig_sw();
    std_adc_conversion_mode_config(ADC_SINGLE_CONVER_MODE);
    std_adc_sampt_time_config(ADC_SAMPTIME_119CYCLES);
    std_adc_wait_mode_enable();
    std_adc_enable();
    std_delayus(ADC_EN_DELAY);
    BSP_ADC_Software_Calibrate();
#else
    /* 旧链路：TIM3 周期触发 ADC，业务侧通过 bsp_adc_get_filtered_voltage() 读取最新 EOC 结果。 */
    tim3_init();
    std_adc_trig_config(ADC_TRIG_HW_EDGE_RISING, ADC_EXTRIG_TIM3_TRGO);
    std_adc_conversion_mode_config(ADC_DISCONTINUOUS_CONVER_MODE);
    std_adc_sampt_time_config(ADC_SAMPTIME_119CYCLES);
    std_adc_fix_sequence_channel_enable(ADC_LIGHT_CH);
    std_adc_wait_mode_enable();
    std_adc_enable();
    std_delayus(ADC_EN_DELAY);
    BSP_ADC_Software_Calibrate();
    std_tim_enable(TIM3);
    std_adc_start_conversion();
#endif
}

/**
 * @brief 读取一次 ADC 转换值（软件触发方式）。
 * @retval uint16_t ADC 原始转换值。
 */
uint16_t BSP_ADC_ReadValue(void)
{
    std_adc_start_conversion();
    while (std_adc_get_flag(ADC_FLAG_EOC) == 0U);
    uint16_t res = std_adc_get_conversion_value();
    std_adc_clear_flag(ADC_FLAG_EOC);
    return res;
}

/**
 * @brief TIM3 初始化。
 * @note TIM3 更新事件作为旧 ADC 链路的 TRGO 触发源，约 20ms 触发一次。
 */
void tim3_init(void)
{
    std_tim_basic_init_t basic_init_struct = {0};

    std_rcc_apb1_clk_enable(RCC_PERIPH_CLK_TIM3);
    basic_init_struct.prescaler = TIM_PSC_VALUE;
    basic_init_struct.period = TIM_ARR_VALUE;
    basic_init_struct.clock_div = TIM_CLOCK_DTS_DIV1;
    std_tim_init(TIM3, &basic_init_struct);
    std_tim_clear_flag(TIM3, TIM_FLAG_UPDATE);
    std_tim_trigout_mode_config(TIM3, TIM_TRIG_OUT_UPDATE);
}
