#include "bsp_adc.h"
#include "bsp_gpio.h"
#include <stdbool.h>

/* 校准相关宏定义，移�?�自原厂 demo */
#define CALFACT_MAX                            (31)
#define CALFACT_MIN                            (-31)
#define ADC_CALFACT_SYMBOL                     (ADC_CALFACT_CALFACT_5)
#define ADC_COMPENSATION_VALUE                 (*(int32_t *)(0x1FFF03CC))

#define TIM_PSC_VALUE                          (12U)   /* 2^12 分�?�，计数时钟 11.7K */
#define TIM_ARR_VALUE                          (234U)  /* �? 20ms */

/* 旧链�?常量：固�? VDDA 估算，仅用于�? QS500-SOC 模式 */
#define VREF_ADC_VDDA_VOLTAGE                  (5000U)
#define ADC_FILTER_ALPHA                       (8U)

#ifndef FEATURE_QS500_SOC_FROM_ADC
#define FEATURE_QS500_SOC_FROM_ADC             (0U)
#endif

#ifndef C_BAT_ADC_DIV
#define C_BAT_ADC_DIV                          (23U)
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
#ifndef C_BAT_LOW_SPLIT_DELTA_10MV
#define C_BAT_LOW_SPLIT_DELTA_10MV             (15U)
#endif

#ifndef C_BAT_48V_1
#define C_BAT_48V_1                            (4650U)
#define C_BAT_48V_2                            (4800U)
#define C_BAT_48V_3                            (5000U)
#define C_BAT_48V_4                            (5200U)
#endif
#ifndef C_BAT_60V_1
#define C_BAT_60V_1                            (5850U)
#define C_BAT_60V_2                            (6100U)
#define C_BAT_60V_3                            (6350U)
#define C_BAT_60V_4                            (6600U)
#endif
#ifndef C_BAT_72V_1
#define C_BAT_72V_1                            (7050U)
#define C_BAT_72V_2                            (7340U)
#define C_BAT_72V_3                            (7670U)
#define C_BAT_72V_4                            (8000U)
#endif

static uint32_t s_v_photo_filtered = 0U;

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
static uint16_t s_bat_adc_hist[16] = {0};
static uint16_t s_bat_vol_hist[10] = {0};
static bool s_bat_adc_inited = false;
static bool s_bat_level_inited = false;
static uint16_t s_bat_voltage_10mv = 0U;
static uint8_t s_bat_set = (uint8_t)C_BAT_DEFAULT_SET;   /* 0=48V,1=60V,2=72V */
static uint8_t s_bat_state = 0U;                          /* 0..4 */
static uint8_t s_bat_buf = 0U;
static uint8_t s_bat_debounce = 0U;

static uint16_t BSP_ADC_ReadChannelRaw(uint32_t channel, bool is_vbgr)
{
    while (std_adc_get_conversion_status()) { ; }
    std_adc_clear_flag(ADC_FLAG_ALL);

    if (is_vbgr) {
        std_adc_internal_channel_vbgr_enable();
        std_delayus(ADC_VBGR_CHANNEL_DELAY);
    }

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

static void BSP_ADC_GetBatteryThresholds(uint8_t bat_set, uint16_t *t1, uint16_t *t2, uint16_t *t3, uint16_t *t4)
{
    if (bat_set == 0U) {
        *t1 = C_BAT_48V_1; *t2 = C_BAT_48V_2; *t3 = C_BAT_48V_3; *t4 = C_BAT_48V_4;
    } else if (bat_set == 2U) {
        *t1 = C_BAT_72V_1; *t2 = C_BAT_72V_2; *t3 = C_BAT_72V_3; *t4 = C_BAT_72V_4;
    } else {
        *t1 = C_BAT_60V_1; *t2 = C_BAT_60V_2; *t3 = C_BAT_60V_3; *t4 = C_BAT_60V_4;
    }
}

static void BSP_ADC_BatteryLevelHandle(void)
{
    uint16_t t1, t2, t3, t4;
    BSP_ADC_GetBatteryThresholds(s_bat_set, &t1, &t2, &t3, &t4);

    if (s_bat_voltage_10mv < t1) {
        s_bat_buf = 0U;
    } else if (s_bat_voltage_10mv < t2) {
        s_bat_buf = 1U;
    } else if (s_bat_voltage_10mv < t3) {
        s_bat_buf = 2U;
    } else if (s_bat_voltage_10mv < t4) {
        s_bat_buf = 3U;
    } else {
        s_bat_buf = 4U;
    }

    if (!s_bat_level_inited) {
        s_bat_level_inited = true;
        s_bat_debounce = 0U;
        s_bat_state = s_bat_buf;
        return;
    }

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
#endif

uint32_t bsp_adc_get_filtered_voltage(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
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

void bsp_adc_battery_update_100ms(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    uint32_t adc_sum = 0U;
    uint32_t vol_sum = 0U;

    for (uint8_t i = 15U; i > 0U; i--) {
        s_bat_adc_hist[i] = s_bat_adc_hist[i - 1U];
    }
    s_bat_adc_hist[0] = BSP_ADC_ReadChannelRaw(ADC_LIGHT_CH, false);

    if (!s_bat_adc_inited) {
        for (uint8_t i = 1U; i < 16U; i++) {
            s_bat_adc_hist[i] = s_bat_adc_hist[0];
        }
        for (uint8_t i = 0U; i < 10U; i++) {
            s_bat_vol_hist[i] = 0U;
        }
        s_bat_adc_inited = true;
    }

    for (uint8_t i = 0U; i < 16U; i++) {
        adc_sum += s_bat_adc_hist[i];
    }
    uint32_t adc_single = (adc_sum >> 4);
    uint32_t vdd_mv = BSP_ADC_ReadVddMv();
    uint32_t vol_raw_10mv = (vdd_mv * adc_single * C_BAT_ADC_DIV) / 40960U;

    for (uint8_t i = 9U; i > 0U; i--) {
        s_bat_vol_hist[i] = s_bat_vol_hist[i - 1U];
    }
    s_bat_vol_hist[0] = (uint16_t)vol_raw_10mv;
    for (uint8_t i = 0U; i < 10U; i++) {
        vol_sum += s_bat_vol_hist[i];
    }
    s_bat_voltage_10mv = (uint16_t)(vol_sum / 10U);

#if C_AUTO_VOL_RANGE
    {
        static uint8_t auto_range_cnt = 0U;
        static uint8_t auto_range_done = 0U;
        if (!auto_range_done) {
            auto_range_cnt++;
            if (auto_range_cnt >= 30U) {
                if (s_bat_voltage_10mv >= C_AUTO_VOL_72V_MIN) {
                    s_bat_set = 2U;
                } else if (s_bat_voltage_10mv <= C_AUTO_VOL_48V_MAX) {
                    s_bat_set = 0U;
                } else {
                    s_bat_set = 1U;
                }
                auto_range_done = 1U;
            }
        }
    }
#else
    s_bat_set = (uint8_t)C_BAT_DEFAULT_SET;
    if (s_bat_set > 2U) s_bat_set = 1U;
#endif

    BSP_ADC_BatteryLevelHandle();
#endif
}

uint16_t bsp_adc_get_battery_voltage_10mv(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    return s_bat_voltage_10mv;
#else
    return 0U;
#endif
}

uint8_t bsp_adc_get_battery_set(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    return s_bat_set;
#else
    return (uint8_t)C_BAT_DEFAULT_SET;
#endif
}

uint8_t bsp_adc_get_battery_level(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    return s_bat_state;
#else
    return 0U;
#endif
}

uint8_t bsp_adc_get_qs500_soc_state(void)
{
#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    uint16_t t1 = 0U, t2 = 0U, t3 = 0U, t4 = 0U;
    BSP_ADC_GetBatteryThresholds(s_bat_set, &t1, &t2, &t3, &t4);
    (void)t2; (void)t3; (void)t4;

    if (s_bat_state == 0U) {
        if ((uint16_t)(s_bat_voltage_10mv + C_BAT_LOW_SPLIT_DELTA_10MV) < t1) return 0U;
        return 1U;
    }
    if (s_bat_state == 1U) return 2U;
    if (s_bat_state == 2U) return 3U;
    if (s_bat_state == 3U) return 4U;
    return 6U;
#else
    return 0U;
#endif
}

/**
* @brief  提升ADC校准系数的精�? (移�?�自原厂 demo)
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
* @brief  ADC初�?�化
*/
void BSP_ADC_Init(void)
{
    std_rcc_apb2_clk_enable(RCC_PERIPH_CLK_ADC);
    std_adc_clock_config(ADC_CK_DIV3);

#if defined(PROJECT_TARGET_QS500) && FEATURE_QS500_SOC_FROM_ADC
    std_adc_trig_sw();
    std_adc_conversion_mode_config(ADC_SINGLE_CONVER_MODE);
    std_adc_sampt_time_config(ADC_SAMPTIME_119CYCLES);
    std_adc_wait_mode_enable();
    std_adc_enable();
    std_delayus(ADC_EN_DELAY);
    BSP_ADC_Software_Calibrate();
#else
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
* @brief  读取一�? ADC �? (�?件触发方�?)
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
* @brief  tim3初�?�化
* @retval �?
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
