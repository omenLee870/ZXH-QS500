#include "yxt_proto.h"
#include "sys_config.h"
#include "bsp_gpio.h"
#include "error_state.h"

#ifndef YXT_COMM_TIMEOUT_MS
#define YXT_COMM_TIMEOUT_MS            (3000U)
#endif

#ifndef YXT_COMM_RECOVER_VALID_FRAMES
#define YXT_COMM_RECOVER_VALID_FRAMES  (3U)
#endif
#ifndef YXT_INPUT_INVERTED
#define YXT_INPUT_INVERTED             (1U)
#endif

// 1. 速度换算系数 (对应你代码中的 C_YXT_SPEED，用于霍尔脉冲模式)
#ifndef C_YXT_SPEED
#define C_YXT_SPEED        18  // 基础比例系数，调大则显示速度变慢，调小则变快
#endif

#ifndef R_YXT_SPEED_SET
#define R_YXT_SPEED_SET    9// 额外修正值，调大则显示速度变慢，调小则变快 (根据实际测试微调)
#endif

#if (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_Y34B_20221224)
#define YXT_FRAME_DATA_BYTES      13U    // DATA0 ~ DATA12
#define YXT_FRAME_TOTAL_BITS      (1U + (YXT_FRAME_DATA_BYTES * 8U))
#define YXT_CHECKSUM_INDEX        12U
#define YXT_CHECKSUM_XOR_BYTES    12U    // DATA0 ~ DATA11
#elif (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_SHARE_V11) || \
      (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_YADEA_V10)
#define YXT_FRAME_DATA_BYTES      12U    // DATA0 ~ DATA11
#define YXT_FRAME_TOTAL_BITS      (1U + (YXT_FRAME_DATA_BYTES * 8U))
#define YXT_CHECKSUM_INDEX        11U
#define YXT_CHECKSUM_XOR_BYTES    11U    // DATA0 ~ DATA10
#else
#error "Unsupported YXT protocol selection. Please check YXT_PROTOCOL_SELECT."
#endif

#define YXT_FRAME_BUFFER_BYTES    13U
#define YXT_SPEED_DEN             (C_YXT_SPEED + R_YXT_SPEED_SET - 9U)
#define YXT_DEVICE_CODE_VALUE     (0x61U)


// 2. SOC 电量格划分区间 (0-100%)
#ifndef SOC_LEVEL_1_LIMIT
#define SOC_LEVEL_1_LIMIT              (20U)   // 第一格临界点
#endif
#ifndef SOC_LEVEL_2_LIMIT
#define SOC_LEVEL_2_LIMIT              (40U)   // 第二格临界点
#endif
#ifndef SOC_LEVEL_3_LIMIT
#define SOC_LEVEL_3_LIMIT              (60U)   // 第三格临界点
#endif
#ifndef SOC_LEVEL_4_LIMIT
#define SOC_LEVEL_4_LIMIT              (80U)   // 第四格临界点
#endif
#ifndef SOC_LEVEL_5_LIMIT
#define SOC_LEVEL_5_LIMIT              (100U)  // 第五格临界点
#endif

#define SPEED_NO_LIMIT 99
#define SPEED_VALUE_MAX_LEVEL_NULL    SPEED_NO_LIMIT //无三速控制器
#define SPEED_VALUE_MAX_LEVEL_1    SPEED_NO_LIMIT // 1档限速
#define SPEED_VALUE_MAX_LEVEL_2    SPEED_NO_LIMIT // 2档限速
#define SPEED_VALUE_MAX_LEVEL_3    SPEED_NO_LIMIT // 3档限速
#define SPEED_VALUE_MAX_LEVEL_4    SPEED_NO_LIMIT // 4档限速

/* --- 滤波与消抖宏参数 (可根据实际手感微调) --- */
#ifndef SPEED_FILTER_ALPHA
#define SPEED_FILTER_ALPHA            (5U)    // 速度滤波系数 (1-7，值越小越平滑但响应越慢)
#endif
#ifndef SPEED_ZERO_LOCK_X100
#define SPEED_ZERO_LOCK_X100          (60U)   // 低速归零阈值(0.60km/h)
#endif
#ifndef SPEED_ZERO_CONFIRM_COUNT
#define SPEED_ZERO_CONFIRM_COUNT      (3U)    // 连续满足低速条件后强制归零
#endif
#ifndef SOC_FILTER_INIT_COUNT
#define SOC_FILTER_INIT_COUNT         (3U)    // 上电初期SOC快速确认帧数
#endif
#ifndef SOC_FILTER_COUNT
#define SOC_FILTER_COUNT              (15U)   // 电量消抖帧数 (连续收到15帧相同的电量等级才跳变）
#endif
#ifndef SOC_DISPLAY_HYSTERESIS_PCT
#define SOC_DISPLAY_HYSTERESIS_PCT    (1U)    // SOC显示滞回区间（单位%）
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

static struct {
    uint8_t  step;
    uint16_t low_cnt;
    uint16_t high_cnt;
    uint16_t timeout_cnt;
    uint8_t  buf[YXT_FRAME_BUFFER_BYTES];
    bool     frame_ready;
    bool     old_level;

    // --- 新增滤波变量 ---
    uint32_t speed_filtered_x100;  // 内部维持 100 倍精度的速度缓存
    uint8_t  speed_zero_cnt;       // 低速归零确认计数器
    bool     soc_inited;           // SOC是否已完成首次有效确认
} s_yxt_core = {0};

YXT_Data_t g_yxt_data = {0};
volatile DashErrorState_t g_dash_error_state = DASH_ERR_NONE;
static bool s_yxt_comm_monitor_inited = false;
static uint32_t s_yxt_last_valid_ms = 0;
static uint8_t s_yxt_recover_valid_cnt = 0;
extern volatile uint32_t sys_tick_1ms;

static void YXT_Update_Comm_State(uint32_t now_ms) {
    if (!s_yxt_comm_monitor_inited) {
        s_yxt_comm_monitor_inited = true;
        s_yxt_last_valid_ms = now_ms;
        g_yxt_data.is_online = true;
        g_dash_error_state = DASH_ERR_NONE;
        return;
    }

    if ((now_ms - s_yxt_last_valid_ms) > YXT_COMM_TIMEOUT_MS) {
        g_yxt_data.is_online = false;
        g_dash_error_state = DASH_ERR_E1_YXT_OFFLINE;
        s_yxt_recover_valid_cnt = 0;
    }
}

static void YXT_On_Invalid_Frame(void) {
    if (g_dash_error_state == DASH_ERR_E1_YXT_OFFLINE) {
        s_yxt_recover_valid_cnt = 0;
    }
}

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

static void YXT_Apply_Speed_Limit_By_Gear(void) {
    if (g_yxt_data.gear >= 4U) {
        if (g_yxt_data.speed > SPEED_VALUE_MAX_LEVEL_4) g_yxt_data.speed = SPEED_VALUE_MAX_LEVEL_4;
    } else if (g_yxt_data.gear == 3U) {
        if (g_yxt_data.speed > SPEED_VALUE_MAX_LEVEL_3) g_yxt_data.speed = SPEED_VALUE_MAX_LEVEL_3;
    } else if (g_yxt_data.gear == 2U) {
        if (g_yxt_data.speed > SPEED_VALUE_MAX_LEVEL_2) g_yxt_data.speed = SPEED_VALUE_MAX_LEVEL_2;
    } else {
        if (g_yxt_data.speed > SPEED_VALUE_MAX_LEVEL_1) g_yxt_data.speed = SPEED_VALUE_MAX_LEVEL_1;
    }
}

static void YXT_Parse_Common_Status(void) {
    g_yxt_data.is_parking = (s_yxt_core.buf[2] >> 1) & 0x01;
    g_yxt_data.is_under_vol = (s_yxt_core.buf[3] >> 3) & 0x01;
    g_yxt_data.is_cruise = (s_yxt_core.buf[3] >> 2) & 0x01;
    g_yxt_data.is_motor_fault = ((s_yxt_core.buf[3] & 0x40U) != 0U) || ((s_yxt_core.buf[3] & 0x01U) != 0U);
    g_yxt_data.is_controller_fault = (s_yxt_core.buf[3] >> 4) & 0x01;
    g_yxt_data.is_throttle_fault = (s_yxt_core.buf[3] >> 5) & 0x01;
    g_yxt_data.is_brake = (s_yxt_core.buf[4] >> 5) & 0x01;
}

/**
 * @brief 速度一阶低通滤波算法
 * 核心公式：$V_{out} = \frac{V_{out} \times (8 - \alpha) + V_{new} \times \alpha}{8}$
 */
static uint8_t Apply_Speed_Filter(uint32_t new_speed_x100) {
    // 采用位移代替除法提高效率；右移前 +4 做四舍五入，减少滤波截断偏差
    uint32_t filt_sum = s_yxt_core.speed_filtered_x100 * (8U - SPEED_FILTER_ALPHA)
                      + new_speed_x100 * SPEED_FILTER_ALPHA;
    s_yxt_core.speed_filtered_x100 = (filt_sum + 4U) >> 3;

    // 低速归零：避免向上取整和滤波残留导致停住后显示 1km/h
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
    
    // 滤波后按 0.01km/h 向上取整显示为整数 km/h
    return (uint8_t)((s_yxt_core.speed_filtered_x100 + 99U) / 100U);
}

static uint8_t Map_SOC_To_Display_State(uint8_t raw_soc_percent)
{
    // 边界处理：80/60/40 归到低一档，20 和 15 归到第一格常亮，10 归到第一格+油壶常亮。
    if (raw_soc_percent > SOC_LEVEL_4_LIMIT) return SOC_STATE_GT80_FIVE_BAR;
    if (raw_soc_percent > SOC_LEVEL_3_LIMIT) return SOC_STATE_61_80_FOUR_BAR;
    if (raw_soc_percent > SOC_LEVEL_2_LIMIT) return SOC_STATE_41_60_THREE_BAR;
    if (raw_soc_percent > SOC_LEVEL_1_LIMIT) return SOC_STATE_21_40_TWO_BAR;
    if (raw_soc_percent >= 15U) return SOC_STATE_15_20_ONE_BAR;
    if (raw_soc_percent >= 10U) return SOC_STATE_10_14_OIL_ON;
    return SOC_STATE_LT10_BLINK;
}

/**
 * @brief SOC直接显示（仅做小滞回防边界抖动）
 */
static uint8_t Apply_SOC_Display(uint8_t raw_soc_percent)
{
    const uint8_t h = (SOC_DISPLAY_HYSTERESIS_PCT > 9U) ? 9U : SOC_DISPLAY_HYSTERESIS_PCT;

    if (!s_yxt_core.soc_inited) {
        s_yxt_core.soc_inited = true;
        g_yxt_data.soc = Map_SOC_To_Display_State(raw_soc_percent);
        return g_yxt_data.soc;
    }
 
    switch (g_yxt_data.soc) {
        case SOC_STATE_LT10_BLINK:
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

void YXT_Sampling_Handler(void) {
    bool cur_level;
#if (YXT_INPUT_INVERTED != 0U)
    // 输入硬件反相时，软件侧翻转
    cur_level = !std_gpio_get_input_pin(GPIO_YXT_PORT, GPIO_YXT_PIN);
#else
    // 输入硬件不反相，直接采样
    cur_level = std_gpio_get_input_pin(GPIO_YXT_PORT, GPIO_YXT_PIN);
#endif
    
    if (++s_yxt_core.timeout_cnt > 500) {
        s_yxt_core.step = 0;
        s_yxt_core.timeout_cnt = 0;
    }

    if (cur_level == s_yxt_core.old_level) {
        if (cur_level) s_yxt_core.high_cnt++;
        else s_yxt_core.low_cnt++;
    } else {
        s_yxt_core.timeout_cnt = 0; 
        
        if (!cur_level) { 
            /* 下降沿：Bit 高电平结束 */
            
            // 接收: 1 起始位 + N*8 数据位
            if (s_yxt_core.step >= 1 && s_yxt_core.step <= YXT_FRAME_TOTAL_BITS) {
                // 跳过第 1 位(起始位)，从第 2 位开始存入 DATA0
                if (s_yxt_core.step >= 2) {
                    uint8_t byte_idx = (s_yxt_core.step - 2) / 8;
                    // 位序 MSB：bit 7 -> bit 0 (解决 8 变 4 的偏移问题)
                    uint8_t bit_idx = 7 - ((s_yxt_core.step - 2) % 8); 

                    if (byte_idx < YXT_FRAME_DATA_BYTES) {
                        if (s_yxt_core.high_cnt > s_yxt_core.low_cnt) {
                            s_yxt_core.buf[byte_idx] |= (1U << bit_idx);
                        } else {
                            s_yxt_core.buf[byte_idx] &= (uint8_t)(~(1U << bit_idx));
                        }
                    }
                }
                
                // 收到最后一位，标志一帧数据收齐
                if (s_yxt_core.step == YXT_FRAME_TOTAL_BITS) s_yxt_core.frame_ready = true;
                s_yxt_core.step++;
            }
            s_yxt_core.low_cnt = 0;
        } else { 
            /* 上升沿：同步信号结束 */
            if (s_yxt_core.low_cnt > 200) {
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
void YXT_Decode_Task(void) {
    uint32_t now_ms = sys_tick_1ms;
    YXT_Update_Comm_State(now_ms);

    // 1. 检查一帧数据是否接收完成
    if (!s_yxt_core.frame_ready) return;
    s_yxt_core.frame_ready = false; // 必须清除标志位

    // 2. 帧头二次验证 (雅迪1.0: DATA0=0x08, DATA1=0x61)
    if (s_yxt_core.buf[0] != 0x08U) {
        YXT_On_Invalid_Frame();
        return;
    }
    if (s_yxt_core.buf[1] != YXT_DEVICE_CODE_VALUE) {
        YXT_On_Invalid_Frame();
        return;
    }

    // 3. 异或校验验证
    uint8_t check_val = 0;
    for (uint8_t i = 0; i < YXT_CHECKSUM_XOR_BYTES; i++) {
        check_val ^= s_yxt_core.buf[i];
    }
    if (check_val != s_yxt_core.buf[YXT_CHECKSUM_INDEX]) {
        YXT_On_Invalid_Frame();
        return;
    }

    // 4. 速度解析（雅迪1.0按霍尔计数模式）
    uint16_t raw_val = (uint16_t)((s_yxt_core.buf[7] << 8) | s_yxt_core.buf[8]);
    uint32_t speed_x100 = ((uint32_t)raw_val * 100U + (YXT_SPEED_DEN / 2U)) / YXT_SPEED_DEN;

    g_yxt_data.speed = Apply_Speed_Filter(speed_x100);

    {
        /* 雅迪1.0: DATA4.D7 为速度模式高位，D1:D0 为低两位。 */
        uint8_t speed_mode = (uint8_t)(((s_yxt_core.buf[4] >> 7) & 0x01U) << 2) |
                             (uint8_t)(s_yxt_core.buf[4] & 0x03U);

        if (speed_mode >= 7U) {
            g_yxt_data.gear = 7U;
        } else if (speed_mode == 0U) {
            /* 无三速控制器时维持 1 档显示，兼容现有 UI 语义。 */
            g_yxt_data.gear = 1U;
        } else {
            g_yxt_data.gear = speed_mode;
        }
    }

    YXT_Apply_Speed_Limit_By_Gear();

    // 5. 电量显示处理（直接显示 + 小滞回）
    Apply_SOC_Display(s_yxt_core.buf[9] & 0x7F);

    // 6. 状态位解析
    YXT_Parse_Common_Status();
    YXT_On_Valid_Frame(now_ms);
}
#elif (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_SHARE_V11)
void YXT_Decode_Task(void) {
    uint32_t now_ms = sys_tick_1ms;
    YXT_Update_Comm_State(now_ms);

    // 1. 检查一帧数据是否接收完成
    if (!s_yxt_core.frame_ready) return;
    s_yxt_core.frame_ready = false;

    // 2. 帧头二次验证 (TLGX 共享1.1)
    if (s_yxt_core.buf[0] != 0x08U) {
        YXT_On_Invalid_Frame();
        return;
    }

    // 3. 异或校验验证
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

    // 4. 速度解析逻辑（共享1.1固定霍尔计数模式）
    {
        uint16_t raw_val = (uint16_t)((s_yxt_core.buf[7] << 8) | s_yxt_core.buf[8]);
        uint32_t speed_x100 = ((uint32_t)raw_val * 100U + (YXT_SPEED_DEN / 2U)) / YXT_SPEED_DEN;
        g_yxt_data.speed = Apply_Speed_Filter(speed_x100);
    }

    /* TLGX 历史档位语义：D6 优先，D1:D0 辅助 */
    if (s_yxt_core.buf[4] & 0x40U) {
        g_yxt_data.gear = 4U;
    } else if ((s_yxt_core.buf[4] & 0x03U) == 0x03U) {
        g_yxt_data.gear = 3U;
    } else if (s_yxt_core.buf[4] & 0x02U) {
        g_yxt_data.gear = 2U;
    } else {
        g_yxt_data.gear = 1U;
    }
    YXT_Apply_Speed_Limit_By_Gear();

    // 5. 电量显示处理（直接显示 + 小滞回）
    Apply_SOC_Display(s_yxt_core.buf[9] & 0x7FU);

    // 6. 状态位解析
    YXT_Parse_Common_Status();
    YXT_On_Valid_Frame(now_ms);
}
#elif (YXT_PROTOCOL_SELECT == YXT_PROTOCOL_Y34B_20221224)
void YXT_Decode_Task(void) {
    uint32_t now_ms = sys_tick_1ms;
    YXT_Update_Comm_State(now_ms);

    if (!s_yxt_core.frame_ready) return;
    s_yxt_core.frame_ready = false;

    if ((s_yxt_core.buf[0] != 0x08U) || (s_yxt_core.buf[1] != YXT_DEVICE_CODE_VALUE)) {
        YXT_On_Invalid_Frame();
        return;
    }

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
            // DATA5.D6=1：实际车速模式（km/h*10）
            speed_x100 = (uint32_t)raw_val * 10U;
        } else {
            // DATA5.D6=0：霍尔计数模式
            speed_x100 = ((uint32_t)raw_val * 100U + (YXT_SPEED_DEN / 2U)) / YXT_SPEED_DEN;
        }
        g_yxt_data.speed = Apply_Speed_Filter(speed_x100);
    }

    /* Y34B 保持历史档位语义，避免回归：D6优先，D1:D0 为辅助。 */
    if (s_yxt_core.buf[4] & 0x40U) {
        g_yxt_data.gear = 4U;
    } else if ((s_yxt_core.buf[4] & 0x03U) == 0x03U) {
        g_yxt_data.gear = 3U;
    } else if (s_yxt_core.buf[4] & 0x02U) {
        g_yxt_data.gear = 2U;
    } else {
        g_yxt_data.gear = 1U;
    }
    YXT_Apply_Speed_Limit_By_Gear();

    Apply_SOC_Display(s_yxt_core.buf[9] & 0x7FU);
    YXT_Parse_Common_Status();
    YXT_On_Valid_Frame(now_ms);
}
#endif
