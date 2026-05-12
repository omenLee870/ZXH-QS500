/**
 * @file drv_ny8_lamp.c
 * @brief QS500 NY8A051H 灯测 DAT 解码驱动。
 * @note TIM1 以 100us 周期调用采样函数，采样函数只做边沿和脉宽识别；
 *       调度器再调用解码任务，把稳定帧转换为左/右转、示廓、雾灯、大灯等业务状态。
 */
#include "drv_ny8_lamp.h"
#include "sys_config.h"
#include "bsp_gpio.h"

#ifndef FEATURE_QS500_NY8_LAMP
#define FEATURE_QS500_NY8_LAMP         (0U)
#endif

#if FEATURE_QS500_NY8_LAMP
/* NY8 DAT 协议时间窗口，单位为 100us Tick。 */
#ifndef NY8_SYNC_LOW_MIN_TICKS
#define NY8_SYNC_LOW_MIN_TICKS    (40U)
#endif
#ifndef NY8_SYNC_LOW_MAX_TICKS
#define NY8_SYNC_LOW_MAX_TICKS    (65U)
#endif
#ifndef NY8_SYNC_HIGH_MIN_TICKS
#define NY8_SYNC_HIGH_MIN_TICKS   (2U)
#endif
#ifndef NY8_SYNC_HIGH_MAX_TICKS
#define NY8_SYNC_HIGH_MAX_TICKS   (5U)
#endif
#ifndef NY8_BIT_SHORT_MIN_TICKS
#define NY8_BIT_SHORT_MIN_TICKS   (2U)
#endif
#ifndef NY8_BIT_SHORT_MAX_TICKS
#define NY8_BIT_SHORT_MAX_TICKS   (4U)
#endif
#ifndef NY8_BIT_LONG_MIN_TICKS
#define NY8_BIT_LONG_MIN_TICKS    (4U)
#endif
#ifndef NY8_BIT_LONG_MAX_TICKS
#define NY8_BIT_LONG_MAX_TICKS    (7U)
#endif
#ifndef NY8_DAT_TIMEOUT_MS
#define NY8_DAT_TIMEOUT_MS        (300U)
#endif
#ifndef NY8_DAT_ACTIVE_HIGH
#define NY8_DAT_ACTIVE_HIGH       (1U)
#endif
#ifndef NY8_DAT_LEFT_BIT
#define NY8_DAT_LEFT_BIT          (0U)
#endif
#ifndef NY8_DAT_RIGHT_BIT
#define NY8_DAT_RIGHT_BIT         (1U)
#endif
#ifndef NY8_DAT_MARKER_BIT
#define NY8_DAT_MARKER_BIT        (2U)
#endif
#ifndef NY8_DAT_FOG_BIT
#define NY8_DAT_FOG_BIT           (3U)
#endif
#ifndef NY8_DAT_HEADLIGHT_BIT
#define NY8_DAT_HEADLIGHT_BIT     (5U)
#endif

/* NY8 帧固定 6bit，bit4 为协议保留位，不允许映射到具体灯光。 */
#define NY8_FRAME_BITS            (6U)
#define NY8_FRAME_INVALID_BIT     (4U)

#if (NY8_DAT_LEFT_BIT >= NY8_FRAME_BITS) || (NY8_DAT_RIGHT_BIT >= NY8_FRAME_BITS) || \
    (NY8_DAT_MARKER_BIT >= NY8_FRAME_BITS) || (NY8_DAT_FOG_BIT >= NY8_FRAME_BITS) || \
    (NY8_DAT_HEADLIGHT_BIT >= NY8_FRAME_BITS)
#error "NY8 lamp bit mapping out of range (valid: 0..5)"
#endif

#if (NY8_DAT_LEFT_BIT == NY8_FRAME_INVALID_BIT) || (NY8_DAT_RIGHT_BIT == NY8_FRAME_INVALID_BIT) || \
    (NY8_DAT_MARKER_BIT == NY8_FRAME_INVALID_BIT) || (NY8_DAT_FOG_BIT == NY8_FRAME_INVALID_BIT) || \
    (NY8_DAT_HEADLIGHT_BIT == NY8_FRAME_INVALID_BIT)
#error "NY8 bit4 is invalid/reserved and cannot be used for lamp mapping"
#endif
#endif

#if FEATURE_QS500_NY8_LAMP
/**
 * @brief NY8 DAT 接收状态机状态。
 */
typedef enum {
    NY8_RX_WAIT_SYNC_LOW = 0,   /* 等待同步头低电平段结束 */
    NY8_RX_WAIT_SYNC_HIGH,      /* 等待同步头高电平段结束 */
    NY8_RX_DATA_BITS,           /* 正在接收 6bit 数据 */
} NY8RxState_t;

/**
 * @brief NY8 DAT 解码运行状态。
 * @note 采样中断写入该状态，低频解码任务消费 frame_ready 并更新 g_ny8_lamp_data。
 */
static struct {
    bool     old_level;           /* 上一次采样电平，用于检测边沿 */
    bool     inited;              /* 采样状态是否已完成首次初始化 */
    uint16_t low_ticks;           /* 当前低电平持续时间，单位 100us */
    uint16_t high_ticks;          /* 当前高电平持续时间，单位 100us */
    uint8_t  rx_state;            /* 当前接收状态机状态 */
    uint8_t  bit_idx;             /* 当前已接收的数据位数量 */
    uint8_t  frame_work;          /* 正在移入的 6bit 帧数据 */
    bool     frame_ready;         /* 是否有一帧完整数据等待解码任务消费 */
    uint8_t  frame_latest;        /* 最近完整接收的一帧原始数据 */
    uint8_t  stable_cnt;          /* 连续相同帧计数，用于低频防抖 */
    uint8_t  last_decoded_frame;  /* 上一次参与稳定判断的帧 */
    uint32_t last_update_ms;      /* 最近一次输出有效灯状态的时间 */
} s_ny8_core = {0};
#endif

/* NY8 灯光状态全局输出，由 UI 层读取并映射为仪表灯图标。 */
NY8Lamp_Data_t g_ny8_lamp_data = {0};

/* 系统 1ms Tick，用于灯测帧超时判定。 */
extern volatile uint32_t sys_tick_1ms;

#if FEATURE_QS500_NY8_LAMP
/**
 * @brief 读取 NY8 DAT 引脚当前电平。
 * @retval true 高电平。
 * @retval false 低电平。
 */
static bool NY8_DAT_ReadLevel(void) {
    return std_gpio_get_input_pin(GPIO_NY8_DAT_PORT, GPIO_NY8_DAT_PIN);
}

/**
 * @brief 将 NY8 帧中的某一位转换为灯光布尔状态。
 * @param frame 6bit 原始帧。
 * @param bit_pos 目标位号。
 * @retval true 该灯状态为有效。
 * @retval false 该灯状态为无效。
 * @note 支持通过 NY8_DAT_ACTIVE_HIGH 配置 bit 电平含义。
 */
static bool NY8_DAT_BitToBool(uint8_t frame, uint8_t bit_pos)
{
    if (bit_pos > 7U) return false;
#if (NY8_DAT_ACTIVE_HIGH != 0U)
    return ((frame & (uint8_t)(1U << bit_pos)) != 0U);
#else
    return ((frame & (uint8_t)(1U << bit_pos)) == 0U);
#endif
}

/**
 * @brief 判断脉宽是否处于指定窗口内。
 */
static bool NY8_IsInRange(uint16_t v, uint16_t min_v, uint16_t max_v)
{
    return (v >= min_v) && (v <= max_v);
}

/**
 * @brief 根据低/高电平宽度解码一个数据位。
 * @param low_ticks 低电平宽度，单位 100us。
 * @param high_ticks 高电平宽度，单位 100us。
 * @param bit_out 输出的数据位。
 * @retval true 成功识别为 0 或 1。
 * @retval false 脉宽不符合协议窗口。
 * @note 协议定义：长低短高为 0，短低长高为 1。
 */
static bool NY8_DecodeBit(uint16_t low_ticks, uint16_t high_ticks, uint8_t *bit_out)
{
    bool low_is_short = NY8_IsInRange(low_ticks, NY8_BIT_SHORT_MIN_TICKS, NY8_BIT_SHORT_MAX_TICKS);
    bool low_is_long = NY8_IsInRange(low_ticks, NY8_BIT_LONG_MIN_TICKS, NY8_BIT_LONG_MAX_TICKS);
    bool high_is_short = NY8_IsInRange(high_ticks, NY8_BIT_SHORT_MIN_TICKS, NY8_BIT_SHORT_MAX_TICKS);
    bool high_is_long = NY8_IsInRange(high_ticks, NY8_BIT_LONG_MIN_TICKS, NY8_BIT_LONG_MAX_TICKS);

    if (low_is_long && high_is_short) {
        *bit_out = 0U;
        return true;
    }
    if (low_is_short && high_is_long) {
        *bit_out = 1U;
        return true;
    }
    return false;
}
#endif

/**
 * @brief NY8 DAT 100us 采样处理函数。
 * @note 由 TIM1 中断调用，只做轻量级边沿检测、脉宽计数和帧拼接，避免在中断里做复杂业务处理。
 */
void Drv_NY8_Lamp_Sampling_Handler(void)
{
#if FEATURE_QS500_NY8_LAMP
    bool cur_level = NY8_DAT_ReadLevel();

    /* 首次进入时只记录当前电平作为边沿判断基准。 */
    if (!s_ny8_core.inited) {
        s_ny8_core.old_level = cur_level;
        s_ny8_core.inited = true;
        return;
    }

    /* 电平未变化时，持续累计当前低/高电平宽度。 */
    if (cur_level == s_ny8_core.old_level) {
        if (!cur_level) {
            if (s_ny8_core.low_ticks < 0xFFFFU) s_ny8_core.low_ticks++;
            /* 低电平过长通常表示总线空闲或丢同步，重置接收状态机等待下一帧。 */
            if (s_ny8_core.low_ticks > (uint16_t)(NY8_SYNC_LOW_MAX_TICKS * 2U)) {
                s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_LOW;
                s_ny8_core.bit_idx = 0U;
                s_ny8_core.frame_work = 0U;
            }
        } else {
            if (s_ny8_core.high_ticks < 0xFFFFU) s_ny8_core.high_ticks++;
        }
        return;
    }

    /* 电平变化说明出现边沿，根据边沿方向判断刚刚结束的是低电平段还是高电平段。 */
    if (cur_level) {
        /* 上升沿：低电平段结束 */
        if (s_ny8_core.rx_state == NY8_RX_WAIT_SYNC_LOW) {
            /* 同步头以约 5ms 低电平开始，识别成功后等待同步高电平。 */
            if (NY8_IsInRange(s_ny8_core.low_ticks, NY8_SYNC_LOW_MIN_TICKS, NY8_SYNC_LOW_MAX_TICKS)) {
                s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_HIGH;
            } else {
                s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_LOW;
            }
        }
        s_ny8_core.high_ticks = 0U;
    } else {
        /* 下降沿：高电平段结束 */
        if (s_ny8_core.rx_state == NY8_RX_WAIT_SYNC_HIGH) {
            /* 同步头高电平识别成功后，进入 6bit 数据接收阶段。 */
            if (NY8_IsInRange(s_ny8_core.high_ticks, NY8_SYNC_HIGH_MIN_TICKS, NY8_SYNC_HIGH_MAX_TICKS)) {
                s_ny8_core.rx_state = NY8_RX_DATA_BITS;
                s_ny8_core.bit_idx = 0U;
                s_ny8_core.frame_work = 0U;
            } else {
                s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_LOW;
            }
        } else if (s_ny8_core.rx_state == NY8_RX_DATA_BITS) {
            uint8_t bit_v = 0U;
            if (NY8_DecodeBit(s_ny8_core.low_ticks, s_ny8_core.high_ticks, &bit_v)) {
                /* bit5 先发：逐位左移并灌入新bit */
                s_ny8_core.frame_work = (uint8_t)((s_ny8_core.frame_work << 1U) | bit_v);
                s_ny8_core.bit_idx++;
                if (s_ny8_core.bit_idx >= NY8_FRAME_BITS) {
                    /* 收满 6bit 后标记 frame_ready，由低频任务做稳定判定和状态输出。 */
                    s_ny8_core.frame_latest = (uint8_t)(s_ny8_core.frame_work & 0x3FU);
                    s_ny8_core.frame_ready = true;
                    s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_LOW;
                }
            } else {
                /* 任意一位脉宽不符合协议窗口，丢弃当前帧并重新等待同步头。 */
                s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_LOW;
                s_ny8_core.bit_idx = 0U;
                s_ny8_core.frame_work = 0U;
            }
        } else {
            s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_LOW;
        }
        s_ny8_core.low_ticks = 0U;
    }

    s_ny8_core.old_level = cur_level;
#endif
}

/**
 * @brief NY8 灯光状态解码任务。
 * @note 由调度器低频调用，负责消费采样中断产生的完整帧，做连续帧稳定判断，并输出灯光状态。
 */
void Drv_NY8_Lamp_Decode_Task(void)
{
#if FEATURE_QS500_NY8_LAMP
    uint32_t now_ms = sys_tick_1ms;

    /* 如果采样中断已经拼出完整帧，本任务取出一帧并清除 ready 标志。 */
    if (s_ny8_core.frame_ready) {
        uint8_t frame_v = s_ny8_core.frame_latest;
        s_ny8_core.frame_ready = false;

        /* 连续收到相同帧才认为稳定，过滤单帧毛刺或边沿误判。 */
        if (frame_v == s_ny8_core.last_decoded_frame) {
            if (s_ny8_core.stable_cnt < 3U) s_ny8_core.stable_cnt++;
        } else {
            s_ny8_core.last_decoded_frame = frame_v;
            s_ny8_core.stable_cnt = 1U;
        }

        /* 连续两帧一致才更新，降低单帧毛刺风险 */
        if (s_ny8_core.stable_cnt >= 2U) {
            /* 按目标板 bit 映射把 6bit 原始帧转换成业务灯光状态。 */
            g_ny8_lamp_data.left_turn = NY8_DAT_BitToBool(frame_v, NY8_DAT_LEFT_BIT);
            g_ny8_lamp_data.right_turn = NY8_DAT_BitToBool(frame_v, NY8_DAT_RIGHT_BIT);
            g_ny8_lamp_data.marker_light = NY8_DAT_BitToBool(frame_v, NY8_DAT_MARKER_BIT);
            g_ny8_lamp_data.fog_light = NY8_DAT_BitToBool(frame_v, NY8_DAT_FOG_BIT);
            g_ny8_lamp_data.headlight = NY8_DAT_BitToBool(frame_v, NY8_DAT_HEADLIGHT_BIT);
            g_ny8_lamp_data.valid = true;
            s_ny8_core.last_update_ms = now_ms;
        }
    }

    /* 超过指定时间没有稳定帧更新，则认为 NY8 DAT 离线，清空所有灯光状态。 */
    if ((now_ms - s_ny8_core.last_update_ms) > NY8_DAT_TIMEOUT_MS) {
        g_ny8_lamp_data.valid = false;
        g_ny8_lamp_data.left_turn = false;
        g_ny8_lamp_data.right_turn = false;
        g_ny8_lamp_data.marker_light = false;
        g_ny8_lamp_data.fog_light = false;
        g_ny8_lamp_data.headlight = false;
        s_ny8_core.stable_cnt = 0U;
    }
#else
    (void)sys_tick_1ms;
#endif
}
