/**
 * @file yxt_proto.c
 * @brief 一线通 YXT 协议采样、收帧和业务数据解析。
 *
 * 该模块分两段工作：
 * 1. YXT_Sampling_Handler() 在 100us 中断中运行，只做边沿计数、同步低电平识别和位缓存。
 * 2. YXT_Decode_Task() 在调度器任务中运行，按目标协议解析完整帧并更新 g_yxt_data。
 */
#include "yxt_proto.h"
#include "sys_config.h"
#include "bsp_gpio.h"
#include "error_state.h"

/* 通信超过该时间没有有效帧，则认为 YXT 离线并上报 E1。 */
#ifndef YXT_COMM_TIMEOUT_MS
#define YXT_COMM_TIMEOUT_MS            (3000U)
#endif

/* 离线后需要连续收到多少帧有效数据，才解除 E1 并恢复在线状态。 */
#ifndef YXT_COMM_RECOVER_VALID_FRAMES
#define YXT_COMM_RECOVER_VALID_FRAMES  (3U)
#endif
#ifndef YXT_INPUT_INVERTED
#define YXT_INPUT_INVERTED             (1U)
#endif
#ifndef YXT_BOOT_PULL_LOW_MS
#define YXT_BOOT_PULL_LOW_MS           (0U)
#endif

/* 速度换算系数，用于霍尔脉冲模式；调大显示速度变慢，调小显示速度变快。 */
#ifndef C_YXT_SPEED
#define C_YXT_SPEED        17
#endif

#ifndef R_YXT_SPEED_SET
#define R_YXT_SPEED_SET    9
#endif

/* 不同一线通协议的帧长度不同，但统一为：1 个起始位 + N 个数据字节。 */
#if (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_Y34B_20221224)
#define YXT_FRAME_DATA_BYTES      13U
#define YXT_FRAME_TOTAL_BITS      (1U + (YXT_FRAME_DATA_BYTES * 8U))
#define YXT_CHECKSUM_INDEX        12U
#define YXT_CHECKSUM_XOR_BYTES    12U
#elif (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_SHARE_V11) || \
      (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_YADEA_V10)
#define YXT_FRAME_DATA_BYTES      12U
#define YXT_FRAME_TOTAL_BITS      (1U + (YXT_FRAME_DATA_BYTES * 8U))
#define YXT_CHECKSUM_INDEX        11U
#define YXT_CHECKSUM_XOR_BYTES    11U
#else
#error "Unsupported YXT protocol selection. Please check YXT_PROTOCOL_SELECT."
#endif

/* 缓冲区按最大协议帧 13 字节分配，12 字节协议只使用前 12 字节。 */
#define YXT_FRAME_BUFFER_BYTES    13U
/* 霍尔计数模式速度换算分母，保留历史项目中的校准公式。 */
#define YXT_SPEED_DEN             (C_YXT_SPEED + R_YXT_SPEED_SET - 9U)
/* 部分协议使用的设备码/帧标识。 */
#define YXT_DEVICE_CODE_VALUE     (0x61U)


/* SOC 电量格划分区间，输入为控制器上报的 0-100% 原始百分比。 */
#ifndef SOC_LEVEL_1_LIMIT
#define SOC_LEVEL_1_LIMIT              (20U)
#endif
#ifndef SOC_LEVEL_2_LIMIT
#define SOC_LEVEL_2_LIMIT              (40U)
#endif
#ifndef SOC_LEVEL_3_LIMIT
#define SOC_LEVEL_3_LIMIT              (60U)
#endif
#ifndef SOC_LEVEL_4_LIMIT
#define SOC_LEVEL_4_LIMIT              (80U)
#endif
#ifndef SOC_LEVEL_5_LIMIT
#define SOC_LEVEL_5_LIMIT              (100U)
#endif

/* --- 滤波与消抖宏参数 (可根据实际手感微调) --- */
#ifndef SPEED_FILTER_ALPHA
#define SPEED_FILTER_ALPHA            (5U)
#endif
#ifndef SPEED_ZERO_LOCK_X100
#define SPEED_ZERO_LOCK_X100          (60U)
#endif
#ifndef SPEED_ZERO_CONFIRM_COUNT
#define SPEED_ZERO_CONFIRM_COUNT      (3U)
#endif
#ifndef SOC_FILTER_INIT_COUNT
#define SOC_FILTER_INIT_COUNT         (3U)
#endif
#ifndef SOC_FILTER_COUNT
#define SOC_FILTER_COUNT              (15U)
#endif
#ifndef SOC_DISPLAY_HYSTERESIS_PCT
#define SOC_DISPLAY_HYSTERESIS_PCT    (1U)
#endif

/* g_yxt_data.soc 输出给 UI 的显示状态，不再只是 0-5 格。
 * 0: SOC < 10%，第一格 + 油壶灯闪烁
 * 1: 10% <= SOC < 15%，第一格 + 油壶灯常亮
 * 2: 15% <= SOC <= 20%，第一格常亮
 * 3: 20% < SOC <= 40%，两格常亮
 * 4: 40% < SOC <= 60%，三格常亮
 * 5: 60% < SOC <= 80%，四格常亮
 * 6: SOC > 80%，五格常亮
 */
#define SOC_STATE_LT10_BLINK          0U
#define SOC_STATE_10_14_OIL_ON        1U
#define SOC_STATE_15_20_ONE_BAR       2U
#define SOC_STATE_21_40_TWO_BAR       3U
#define SOC_STATE_41_60_THREE_BAR     4U
#define SOC_STATE_61_80_FOUR_BAR      5U
#define SOC_STATE_GT80_FIVE_BAR       6U

/* 协议采样/解码核心状态。
 * 中断只写 step/计数/buf/frame_ready，调度任务在 frame_ready 后解析 buf。
 */
static struct {
    uint8_t  step;                     /* 当前接收到第几个 bit，1 为起始位。 */
    uint16_t low_cnt;                  /* 当前低电平持续时间，单位为 100us 采样 tick。 */
    uint16_t high_cnt;                 /* 当前高电平持续时间，单位为 100us 采样 tick。 */
    uint16_t timeout_cnt;              /* 无有效边沿超时计数，用于丢弃半帧。 */
    uint8_t  buf[YXT_FRAME_BUFFER_BYTES]; /* 收到的 DATA 字节缓存。 */
    bool     frame_ready;              /* 一帧接收完成标志，由任务侧消费并清零。 */
    bool     old_level;                /* 上一次采样电平，用于检测上升沿/下降沿。 */

    uint32_t speed_filtered_x100;      /* 100 倍精度速度滤波缓存，单位 0.01km/h。 */
    uint8_t  speed_zero_cnt;           /* 低速归零确认计数器。 */
    bool     soc_inited;               /* SOC 是否已完成首次有效确认。 */
} s_yxt_core = {0};
/* 一线通输出给 UI/业务层的全局数据。 */
YXT_Data_t g_yxt_data = {0};
/* 当前仪表错误状态，YXT 离线时置为 E1。 */
volatile DashErrorState_t g_dash_error_state = DASH_ERR_NONE;
/* 通信监控状态：记录初始化、最后有效帧时间和恢复防抖帧数。 */
static bool s_yxt_comm_monitor_inited = false;
static uint32_t s_yxt_last_valid_ms = 0;
static uint8_t s_yxt_recover_valid_cnt = 0;
/* 系统毫秒节拍，由调度任务用于判断通信超时。 */
extern volatile uint32_t sys_tick_1ms;

static bool YXT_Read_Input_Level(void)
{
#if (YXT_INPUT_INVERTED != 0U)
    /* 输入硬件反相时，软件侧翻转。 */
    return !std_gpio_get_input_pin(GPIO_YXT_PORT, GPIO_YXT_PIN);
#else
    /* 输入硬件不反相，直接采样。 */
    return std_gpio_get_input_pin(GPIO_YXT_PORT, GPIO_YXT_PIN);
#endif
}

#if (YXT_BOOT_PULL_LOW_MS > 0U)
static bool s_yxt_boot_pull_low_active = true;

static void YXT_Config_Input_After_Boot_Pull_Low(void)
{
    std_gpio_init_t gpio_init;

    gpio_init.pin         = GPIO_YXT_PIN;
    gpio_init.mode        = GPIO_MODE_INPUT;
    gpio_init.pull        = GPIO_PULLUP;
    gpio_init.output_type = GPIO_OUTPUT_PUSHPULL;
    gpio_init.alternate   = 0U;
    std_gpio_init(GPIO_YXT_PORT, &gpio_init);

    s_yxt_core.step = 0U;
    s_yxt_core.low_cnt = 0U;
    s_yxt_core.high_cnt = 0U;
    s_yxt_core.timeout_cnt = 0U;
    s_yxt_core.frame_ready = false;
    s_yxt_core.old_level = YXT_Read_Input_Level();
    s_yxt_comm_monitor_inited = true;
    s_yxt_last_valid_ms = sys_tick_1ms;
    s_yxt_recover_valid_cnt = 0U;
    for (uint8_t i = 0U; i < YXT_FRAME_BUFFER_BYTES; i++) {
        s_yxt_core.buf[i] = 0U;
    }
}

static bool YXT_Is_Boot_Pull_Low_Active(void)
{
    if (!s_yxt_boot_pull_low_active) {
        return false;
    }

    if (sys_tick_1ms < YXT_BOOT_PULL_LOW_MS) {
        return true;
    }

    s_yxt_boot_pull_low_active = false;
    YXT_Config_Input_After_Boot_Pull_Low();
    return false;
}
#endif

/**
 * @brief 一线通离线时，将输出状态逆向初始化为默认值。
 *
 * 目的：
 * 1) 避免离线后沿用上一帧速度导致“显示为0但里程继续累计”；
 * 2) 避免离线后故障/档位/灯状态残留在 UI；
 * 3) 复位速度/SOC 相关滤波状态，恢复后首帧可快速建立新状态。
 */
static void YXT_Reset_Output_On_Offline(void) {
    g_yxt_data.speed = 0U;
    g_yxt_data.gear = 0U;
    g_yxt_data.soc_percent = 0U;
    g_yxt_data.soc = SOC_STATE_LT10_BLINK;
    g_yxt_data.current_ma = 0U;
    g_yxt_data.is_parking = false;
    g_yxt_data.is_reverse = false;
    g_yxt_data.is_under_vol = false;
    g_yxt_data.is_brake = false;
    g_yxt_data.is_tcs = false;
    g_yxt_data.is_motor_fault = false;
    g_yxt_data.is_controller_fault = false;
    g_yxt_data.is_throttle_fault = false;
    g_yxt_data.is_online = false;

    s_yxt_core.speed_filtered_x100 = 0U;
    s_yxt_core.speed_zero_cnt = 0U;
    s_yxt_core.soc_inited = false;
}

/**
 * @brief 更新一线通通信在线/超时状态。
 *
 * 该函数每次解码任务运行时都会调用，即使当前还没有收到完整帧，也会检查超时。
 */
static void YXT_Update_Comm_State(uint32_t now_ms) {
    if (!s_yxt_comm_monitor_inited) {
        /* 首次进入时建立监控基准，避免上电瞬间直接报离线。 */
        s_yxt_comm_monitor_inited = true;
        s_yxt_last_valid_ms = now_ms;
        g_yxt_data.is_online = true;
        g_dash_error_state = DASH_ERR_NONE;
        return;
    }

    /* 超过设定时间没有有效帧，认为控制器通信丢失，UI 将显示 E1。 */
    if ((now_ms - s_yxt_last_valid_ms) > YXT_COMM_TIMEOUT_MS) {
        YXT_Reset_Output_On_Offline();
        g_dash_error_state = DASH_ERR_E1_YXT_OFFLINE;
        s_yxt_recover_valid_cnt = 0;
    }
}

/**
 * @brief 处理无效帧。
 *
 * 离线恢复过程中只要出现无效帧，就重新累计连续有效帧数量。
 */
static void YXT_On_Invalid_Frame(void) {
    if (g_dash_error_state == DASH_ERR_E1_YXT_OFFLINE) {
        s_yxt_recover_valid_cnt = 0;
    }
}

/**
 * @brief 处理有效帧并维护离线恢复防抖。
 *
 * 正常在线时，一帧有效数据即可刷新在线状态；已经报 E1 后，
 * 必须连续收到 YXT_COMM_RECOVER_VALID_FRAMES 帧有效数据才解除故障。
 */
static void YXT_On_Valid_Frame(uint32_t now_ms) {
    s_yxt_last_valid_ms = now_ms;
    if (g_dash_error_state == DASH_ERR_E1_YXT_OFFLINE) {
        if (s_yxt_recover_valid_cnt < YXT_COMM_RECOVER_VALID_FRAMES) {
            s_yxt_recover_valid_cnt++;
        }

        if (s_yxt_recover_valid_cnt >= YXT_COMM_RECOVER_VALID_FRAMES) {
            g_yxt_data.is_online = true;
            g_dash_error_state = DASH_ERR_NONE;
            s_yxt_recover_valid_cnt = 0;
        } else {
            g_yxt_data.is_online = false;
        }
    } else {
        g_yxt_data.is_online = true;
        g_dash_error_state = DASH_ERR_NONE;
        s_yxt_recover_valid_cnt = 0;
    }
}

/**
 * @brief 根据当前档位对显示速度做上限保护。
 *
 * 限速模式下按档位上限限幅；解除限速直接放到 99。
 * 限速模式来源于目标配置 SPEED_LIMIT_MANUAL_MODE，不再绑定协议位。
 */
static void YXT_Apply_Speed_Limit_By_Gear(void) {
    uint8_t speed_max = 99U;

    if (SPEED_LIMIT_MANUAL_MODE != 0U) {
        if (g_yxt_data.gear >= 4U) {
            speed_max = SPEED_VALUE_MAX_LEVEL_4;
        } else if (g_yxt_data.gear == 3U) {
            speed_max = SPEED_VALUE_MAX_LEVEL_3;
        } else if (g_yxt_data.gear == 2U) {
            speed_max = SPEED_VALUE_MAX_LEVEL_2;
        } else if (g_yxt_data.gear == 1U) {
            speed_max = SPEED_VALUE_MAX_LEVEL_1;
        } else {
            speed_max = SPEED_VALUE_MAX_LEVEL_0;
        }
    }

    if (g_yxt_data.speed > speed_max) {
        g_yxt_data.speed = speed_max;
    }
}

/**
 * @brief 解析多个协议版本共用的状态位。
 *
 * 当前三个协议版本对 P 档、欠压、TCS、故障、刹车等状态位使用同一组 DATA 字节。
 */
static void YXT_Parse_Common_Status(void) {
    g_yxt_data.is_parking = (s_yxt_core.buf[2] >> 1) & 0x01;
    g_yxt_data.is_reverse = false;
    g_yxt_data.is_under_vol = (s_yxt_core.buf[3] >> 3) & 0x01;
    g_yxt_data.is_tcs = (s_yxt_core.buf[3] >> 2) & 0x01;
    g_yxt_data.is_motor_fault = ((s_yxt_core.buf[3] & 0x40U) != 0U) || ((s_yxt_core.buf[3] & 0x01U) != 0U);
    g_yxt_data.is_controller_fault = (s_yxt_core.buf[3] >> 4) & 0x01;
    g_yxt_data.is_throttle_fault = (s_yxt_core.buf[3] >> 5) & 0x01;
    g_yxt_data.is_brake = (s_yxt_core.buf[4] >> 5) & 0x01;
}

/**
 * @brief 速度一阶低通滤波算法
 *
 * 内部用 100 倍精度保存速度，避免小数部分在多次滤波中被过早截断。
 * 核心公式：Vout = (Vout * (8 - alpha) + Vnew * alpha) / 8。
 */
static uint8_t Apply_Speed_Filter(uint32_t new_speed_x100) {
    uint32_t alpha = SPEED_FILTER_ALPHA;

    /* 原始速度为 0 时用最大 alpha 一步归零，避免滤波衰减过程造成显示闪烁。 */
    if (new_speed_x100 == 0U) {
        alpha = 8U;
    }

    /* 采用位移代替除法；右移前 +4 做四舍五入，减少滤波截断偏差。 */
    uint32_t filt_sum = s_yxt_core.speed_filtered_x100 * (8U - alpha)
                      + new_speed_x100 * alpha;
    s_yxt_core.speed_filtered_x100 = (filt_sum + 4U) >> 3;

    /* 低速归零：避免向上取整和滤波残留导致停车后仍显示 1km/h。 */
    if ((new_speed_x100 <= SPEED_ZERO_LOCK_X100) &&
        (s_yxt_core.speed_filtered_x100 <= SPEED_ZERO_LOCK_X100)) {
        if (s_yxt_core.speed_zero_cnt < SPEED_ZERO_CONFIRM_COUNT) {
            s_yxt_core.speed_zero_cnt++;
        }
        if (s_yxt_core.speed_zero_cnt >= SPEED_ZERO_CONFIRM_COUNT) {
            s_yxt_core.speed_filtered_x100 = 0U;
            return 0U;
        }
    } else {
        s_yxt_core.speed_zero_cnt = 0U;
    }
    
    /* 滤波后按 0.01km/h 向上取整显示为整数 km/h。 */
    return (uint8_t)((s_yxt_core.speed_filtered_x100 + 99U) / 100U);
}

/**
 * @brief 将原始 SOC 百分比映射为 UI 显示状态。
 */
static uint8_t Map_SOC_To_Display_State(uint8_t raw_soc_percent)
{
    /* 边界处理：80/60/40 归到低一档，20 和 15 归到第一格常亮。 */
    if (raw_soc_percent > SOC_LEVEL_4_LIMIT) return SOC_STATE_GT80_FIVE_BAR;
    if (raw_soc_percent > SOC_LEVEL_3_LIMIT) return SOC_STATE_61_80_FOUR_BAR;
    if (raw_soc_percent > SOC_LEVEL_2_LIMIT) return SOC_STATE_41_60_THREE_BAR;
    if (raw_soc_percent > SOC_LEVEL_1_LIMIT) return SOC_STATE_21_40_TWO_BAR;
    if (raw_soc_percent >= 15U) return SOC_STATE_15_20_ONE_BAR;
    if (raw_soc_percent >= 10U) return SOC_STATE_10_14_OIL_ON;
    return SOC_STATE_LT10_BLINK;
}

/**
 * @brief SOC 直接显示，带小滞回防止边界抖动。
 *
 * 当前状态如果仍处在滞回窗口内，就保持原显示状态；
 * 只有离开窗口后才重新映射，避免 SOC 在临界点附近频繁跳格。
 */
static uint8_t Apply_SOC_Display(uint8_t raw_soc_percent)
{
    const uint8_t h = (SOC_DISPLAY_HYSTERESIS_PCT > 9U) ? 9U : SOC_DISPLAY_HYSTERESIS_PCT;

    if (!s_yxt_core.soc_inited) {
        /* 首帧 SOC 直接建立显示状态，避免上电后长时间空白。 */
        s_yxt_core.soc_inited = true;
        g_yxt_data.soc = Map_SOC_To_Display_State(raw_soc_percent);
        return g_yxt_data.soc;
    }

    switch (g_yxt_data.soc) {
        case SOC_STATE_LT10_BLINK:
            /* 低于 10% 的闪烁区，需要超过 10%+滞回后才退出。 */
            if (raw_soc_percent < (uint8_t)(10U + h)) return g_yxt_data.soc;
            break;
        case SOC_STATE_10_14_OIL_ON:
            if ((raw_soc_percent >= (uint8_t)(10U - h)) &&
                (raw_soc_percent <  (uint8_t)(15U + h))) return g_yxt_data.soc;
            break;
        case SOC_STATE_15_20_ONE_BAR:
            if ((raw_soc_percent >= (uint8_t)(15U - h)) &&
                (raw_soc_percent <= (uint8_t)(SOC_LEVEL_1_LIMIT + h))) return g_yxt_data.soc;
            break;
        case SOC_STATE_21_40_TWO_BAR:
            if ((raw_soc_percent >  (uint8_t)(SOC_LEVEL_1_LIMIT - h)) &&
                (raw_soc_percent <= (uint8_t)(SOC_LEVEL_2_LIMIT + h))) return g_yxt_data.soc;
            break;
        case SOC_STATE_41_60_THREE_BAR:
            if ((raw_soc_percent >  (uint8_t)(SOC_LEVEL_2_LIMIT - h)) &&
                (raw_soc_percent <= (uint8_t)(SOC_LEVEL_3_LIMIT + h))) return g_yxt_data.soc;
            break;
        case SOC_STATE_61_80_FOUR_BAR:
            if ((raw_soc_percent >  (uint8_t)(SOC_LEVEL_3_LIMIT - h)) &&
                (raw_soc_percent <= (uint8_t)(SOC_LEVEL_4_LIMIT + h))) return g_yxt_data.soc;
            break;
        case SOC_STATE_GT80_FIVE_BAR:
            if (raw_soc_percent > (uint8_t)(SOC_LEVEL_4_LIMIT - h)) return g_yxt_data.soc;
            break;
        default:
            break;
    }

    g_yxt_data.soc = Map_SOC_To_Display_State(raw_soc_percent);
    return g_yxt_data.soc;
}

/**
 * @brief 一线通 100us 采样处理。
 *
 * 该函数运行在定时器中断中，只做确定性很强的轻量工作：
 * - 读取当前电平并处理硬件反相。
 * - 统计高/低电平持续 tick。
 * - 通过长低电平识别同步起点。
 * - 在下降沿比较高低电平宽度，得到当前 bit 值并写入帧缓存。
 */
void YXT_Sampling_Handler(void) {
    bool cur_level;
#if (YXT_BOOT_PULL_LOW_MS > 0U)
    if (YXT_Is_Boot_Pull_Low_Active()) {
        return;
    }
#endif

    cur_level = YXT_Read_Input_Level();
    
    /* 长时间没有有效边沿时丢弃当前半帧，等待下一次同步低电平。 */
    if (++s_yxt_core.timeout_cnt > 500) {
        s_yxt_core.step = 0;
        s_yxt_core.timeout_cnt = 0;
    }

    if (cur_level == s_yxt_core.old_level) {
        /* 电平未变化，持续累加当前高/低电平宽度。 */
        if (cur_level) s_yxt_core.high_cnt++;
        else s_yxt_core.low_cnt++;
    } else {
        s_yxt_core.timeout_cnt = 0; 
        
        if (!cur_level) { 
            /* 下降沿：Bit 高电平结束 */
            
            /* 接收格式：1 个起始位 + N*8 个数据位。 */
            if (s_yxt_core.step >= 1 && s_yxt_core.step <= YXT_FRAME_TOTAL_BITS) {
                /* 跳过第 1 位起始位，从第 2 位开始存入 DATA0。 */
                if (s_yxt_core.step >= 2) {
                    uint8_t byte_idx = (s_yxt_core.step - 2) / 8;
                    /* 位序为 MSB first：bit7 到 bit0。 */
                    uint8_t bit_idx = 7 - ((s_yxt_core.step - 2) % 8); 

                    if (byte_idx < YXT_FRAME_DATA_BYTES) {
                        /* 高电平宽于低电平判 1，否则判 0。 */
                        if (s_yxt_core.high_cnt > s_yxt_core.low_cnt) {
                            s_yxt_core.buf[byte_idx] |= (1U << bit_idx);
                        } else {
                            s_yxt_core.buf[byte_idx] &= (uint8_t)(~(1U << bit_idx));
                        }
                    }
                }
                
                /* 收到最后一位后只置 frame_ready，具体解析留给调度任务。 */
                if (s_yxt_core.step == YXT_FRAME_TOTAL_BITS) s_yxt_core.frame_ready = true;
                s_yxt_core.step++;
            }
            s_yxt_core.low_cnt = 0;
        } else { 
            /* 上升沿：同步信号结束 */
            if (s_yxt_core.low_cnt > 200) {
                /* 长低电平作为同步头，重新开始接收并清空旧帧缓存。 */
                s_yxt_core.step = 1; 
                for(uint8_t i = 0; i < YXT_FRAME_BUFFER_BYTES; i++) s_yxt_core.buf[i] = 0;
            }
            s_yxt_core.high_cnt = 0;
        }
        s_yxt_core.old_level = cur_level;
    }
}

/**
 * @brief 一线通数据解析任务 (建议 10ms - 20ms 调用一次)
 * 支持协议：Y34B / TLGX共享1.1 / 雅迪1.0（由 YXT_PROTOCOL_SELECT 宏选择）
 */
#if (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_YADEA_V10)
/**
 * @brief 雅迪 1.0 协议解析任务。
 *
 * 帧流程：检查完整帧 -> 校验 DATA0/DATA1 帧头 -> 异或校验 ->
 * 霍尔计数速度换算 -> 档位模式解析 -> SOC/状态位输出。
 */
void YXT_Decode_Task(void) {
    uint32_t now_ms = sys_tick_1ms;
    YXT_Update_Comm_State(now_ms);

    /* 1. 检查一帧数据是否接收完成，没有完整帧时只做通信超时维护。 */
    if (!s_yxt_core.frame_ready) return;
    s_yxt_core.frame_ready = false; /* 必须清除标志位，避免同一帧被重复解析。 */

    /* 2. 帧头二次验证，雅迪 1.0 要求 DATA0=0x08、DATA1=0x61。 */
    if (s_yxt_core.buf[0] != 0x08U) {
        YXT_On_Invalid_Frame();
        return;
    }
    if (s_yxt_core.buf[1] != YXT_DEVICE_CODE_VALUE) {
        YXT_On_Invalid_Frame();
        return;
    }

    /* 3. DATA0 到校验前一字节逐字节异或，结果必须等于校验字节。 */
    uint8_t check_val = 0;
    for (uint8_t i = 0; i < YXT_CHECKSUM_XOR_BYTES; i++) {
        check_val ^= s_yxt_core.buf[i];
    }
    if (check_val != s_yxt_core.buf[YXT_CHECKSUM_INDEX]) {
        YXT_On_Invalid_Frame();
        return;
    }

    /* 4. 速度解析：雅迪 1.0 按霍尔计数模式换算为 0.01km/h 后滤波。 */
    uint16_t raw_val = (uint16_t)((s_yxt_core.buf[7] << 8) | s_yxt_core.buf[8]);
    uint32_t speed_x100 = ((uint32_t)raw_val * 100U + (YXT_SPEED_DEN / 2U)) / YXT_SPEED_DEN;

    g_yxt_data.speed = Apply_Speed_Filter(speed_x100);

    {
        /* 雅迪1.0: DATA4.D7 为速度模式高位，D1:D0 为低两位。 */
        uint8_t speed_mode = (uint8_t)(((s_yxt_core.buf[4] >> 7) & 0x01U) << 2) |
                             (uint8_t)(s_yxt_core.buf[4] & 0x03U);

        if (speed_mode >= 7U) {
            g_yxt_data.gear = 7U;
        } else {
            /* 挡位默认 0，仅在收到明确档位编码时显示对应档位。 */
            g_yxt_data.gear = speed_mode;
        }

    }

    YXT_Apply_Speed_Limit_By_Gear();

    /* 5. 电量显示处理：DATA9 低 7bit 是原始 SOC 百分比。 */
    {
        uint8_t raw_soc_percent = (uint8_t)(s_yxt_core.buf[9] & 0x7FU);
        if (raw_soc_percent > 100U) {
            raw_soc_percent = 100U;
        }
        g_yxt_data.soc_percent = raw_soc_percent;
        Apply_SOC_Display(raw_soc_percent);
    }

    /* 6. 状态位解析并刷新通信在线状态。 */
    YXT_Parse_Common_Status();
    /* 雅迪1.0: DATA5.D2 表示 R 档状态。该赋值放在共用状态解析之后，避免被覆盖。 */
    g_yxt_data.is_reverse = ((s_yxt_core.buf[5] >> 2) & 0x01U) != 0U;
    YXT_On_Valid_Frame(now_ms);
}
#elif (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_SHARE_V11)
/**
 * @brief TLGX 共享 1.1 协议解析任务。
 *
 * 该协议帧长为 12 字节，只校验 DATA0 帧头；速度固定按霍尔计数模式换算。
 */
void YXT_Decode_Task(void) {
    uint32_t now_ms = sys_tick_1ms;
    YXT_Update_Comm_State(now_ms);

    /* 1. 检查一帧数据是否接收完成。 */
    if (!s_yxt_core.frame_ready) return;
    s_yxt_core.frame_ready = false;

    /* 2. 帧头二次验证，TLGX 共享 1.1 只要求 DATA0=0x08。 */
    if (s_yxt_core.buf[0] != 0x08U) {
        YXT_On_Invalid_Frame();
        return;
    }

    /* 3. 异或校验验证。 */
    {
        uint8_t check_val = 0U;
        for (uint8_t i = 0U; i < YXT_CHECKSUM_XOR_BYTES; i++) {
            check_val ^= s_yxt_core.buf[i];
        }
        if (check_val != s_yxt_core.buf[YXT_CHECKSUM_INDEX]) {
            YXT_On_Invalid_Frame();
            return;
        }
    }

    /* 4. 速度解析逻辑，固定按霍尔计数模式换算后进入统一滤波。 */
    {
        uint16_t raw_val = (uint16_t)((s_yxt_core.buf[7] << 8) | s_yxt_core.buf[8]);
        uint32_t speed_x100 = ((uint32_t)raw_val * 100U + (YXT_SPEED_DEN / 2U)) / YXT_SPEED_DEN;
        g_yxt_data.speed = Apply_Speed_Filter(speed_x100);
    }

    /* TLGX 档位语义：D6 优先，D1:D0 辅助；无明确档位时保持 0 档。 */
    if (s_yxt_core.buf[4] & 0x40U) {
        g_yxt_data.gear = 4U;
    } else if ((s_yxt_core.buf[4] & 0x03U) == 0x03U) {
        g_yxt_data.gear = 3U;
    } else if (s_yxt_core.buf[4] & 0x02U) {
        g_yxt_data.gear = 2U;
    } else {
        g_yxt_data.gear = 0U;
    }
    YXT_Apply_Speed_Limit_By_Gear();

    /* 5. 电量显示处理。 */
    {
        uint8_t raw_soc_percent = (uint8_t)(s_yxt_core.buf[9] & 0x7FU);
        if (raw_soc_percent > 100U) {
            raw_soc_percent = 100U;
        }
        g_yxt_data.soc_percent = raw_soc_percent;
        Apply_SOC_Display(raw_soc_percent);
    }

    /* 6. 状态位解析并刷新通信在线状态。 */
    YXT_Parse_Common_Status();
    YXT_On_Valid_Frame(now_ms);
}
#elif (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_Y34B_20221224)
/**
 * @brief Y34B 2022-12-24 协议解析任务。
 *
 * 该协议帧长为 13 字节，DATA5.D6 决定速度字段是实际车速模式还是霍尔计数模式。
 */
void YXT_Decode_Task(void) {
    uint32_t now_ms = sys_tick_1ms;
    YXT_Update_Comm_State(now_ms);

    /* 1. 没有完整帧则返回，通信超时状态已在 YXT_Update_Comm_State() 中维护。 */
    if (!s_yxt_core.frame_ready) return;
    s_yxt_core.frame_ready = false;

    /* 2. Y34B 帧头要求 DATA0=0x08 且 DATA1=设备码 0x61。 */
    if ((s_yxt_core.buf[0] != 0x08U) || (s_yxt_core.buf[1] != YXT_DEVICE_CODE_VALUE)) {
        YXT_On_Invalid_Frame();
        return;
    }

    /* 3. 13 字节协议使用 DATA0~DATA11 的异或值校验 DATA12。 */
    uint8_t check_val = 0U;
    for (uint8_t i = 0U; i < YXT_CHECKSUM_XOR_BYTES; i++) {
        check_val ^= s_yxt_core.buf[i];
    }
    if (check_val != s_yxt_core.buf[YXT_CHECKSUM_INDEX]) {
        YXT_On_Invalid_Frame();
        return;
    }

    {
        uint16_t raw_val = (uint16_t)((s_yxt_core.buf[7] << 8) | s_yxt_core.buf[8]);
        uint32_t speed_x100;

        if ((s_yxt_core.buf[5] & 0x40U) != 0U) {
            /* DATA5.D6=1：实际车速模式，raw 为 km/h*10。 */
            speed_x100 = (uint32_t)raw_val * 10U;
        } else {
            /* DATA5.D6=0：霍尔计数模式，沿用 YXT_SPEED_DEN 校准公式。 */
            speed_x100 = ((uint32_t)raw_val * 100U + (YXT_SPEED_DEN / 2U)) / YXT_SPEED_DEN;
        }
        g_yxt_data.speed = Apply_Speed_Filter(speed_x100);
    }

    /* Y34B 档位语义：D6 优先，D1:D0 为辅助；无明确档位时保持 0 档。 */
    if (s_yxt_core.buf[4] & 0x40U) {
        g_yxt_data.gear = 4U;
    } else if ((s_yxt_core.buf[4] & 0x03U) == 0x03U) {
        g_yxt_data.gear = 3U;
    } else if (s_yxt_core.buf[4] & 0x02U) {
        g_yxt_data.gear = 2U;
    } else {
        g_yxt_data.gear = 0U;
    }
    YXT_Apply_Speed_Limit_By_Gear();

    /* 4. SOC 和通用状态位与另外两个协议共用解析函数。 */
    {
        uint8_t raw_soc_percent = (uint8_t)(s_yxt_core.buf[9] & 0x7FU);
        if (raw_soc_percent > 100U) {
            raw_soc_percent = 100U;
        }
        g_yxt_data.soc_percent = raw_soc_percent;
        Apply_SOC_Display(raw_soc_percent);
    }
    YXT_Parse_Common_Status();
    YXT_On_Valid_Frame(now_ms);
}
#endif
