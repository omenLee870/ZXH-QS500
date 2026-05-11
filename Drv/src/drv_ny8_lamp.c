#include "drv_ny8_lamp.h"
#include "sys_config.h"
#include "bsp_gpio.h"

#ifndef FEATURE_QS500_NY8_LAMP
#define FEATURE_QS500_NY8_LAMP         (0U)
#endif

#if FEATURE_QS500_NY8_LAMP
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
typedef enum {
    NY8_RX_WAIT_SYNC_LOW = 0,
    NY8_RX_WAIT_SYNC_HIGH,
    NY8_RX_DATA_BITS,
} NY8RxState_t;

static struct {
    bool     old_level;
    bool     inited;
    uint16_t low_ticks;
    uint16_t high_ticks;
    uint8_t  rx_state;
    uint8_t  bit_idx;
    uint8_t  frame_work;
    bool     frame_ready;
    uint8_t  frame_latest;
    uint8_t  stable_cnt;
    uint8_t  last_decoded_frame;
    uint32_t last_update_ms;
} s_ny8_core = {0};
#endif

NY8Lamp_Data_t g_ny8_lamp_data = {0};
extern volatile uint32_t sys_tick_1ms;

#if FEATURE_QS500_NY8_LAMP
static bool NY8_DAT_ReadLevel(void) {
    return std_gpio_get_input_pin(GPIO_NY8_DAT_PORT, GPIO_NY8_DAT_PIN);
}

static bool NY8_DAT_BitToBool(uint8_t frame, uint8_t bit_pos)
{
    if (bit_pos > 7U) return false;
#if (NY8_DAT_ACTIVE_HIGH != 0U)
    return ((frame & (uint8_t)(1U << bit_pos)) != 0U);
#else
    return ((frame & (uint8_t)(1U << bit_pos)) == 0U);
#endif
}

static bool NY8_IsInRange(uint16_t v, uint16_t min_v, uint16_t max_v)
{
    return (v >= min_v) && (v <= max_v);
}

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

void Drv_NY8_Lamp_Sampling_Handler(void)
{
#if FEATURE_QS500_NY8_LAMP
    bool cur_level = NY8_DAT_ReadLevel();

    if (!s_ny8_core.inited) {
        s_ny8_core.old_level = cur_level;
        s_ny8_core.inited = true;
        return;
    }

    if (cur_level == s_ny8_core.old_level) {
        if (!cur_level) {
            if (s_ny8_core.low_ticks < 0xFFFFU) s_ny8_core.low_ticks++;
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

    if (cur_level) {
        /* 上升沿：低电平段结束 */
        if (s_ny8_core.rx_state == NY8_RX_WAIT_SYNC_LOW) {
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
                    s_ny8_core.frame_latest = (uint8_t)(s_ny8_core.frame_work & 0x3FU);
                    s_ny8_core.frame_ready = true;
                    s_ny8_core.rx_state = NY8_RX_WAIT_SYNC_LOW;
                }
            } else {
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

void Drv_NY8_Lamp_Decode_Task(void)
{
#if FEATURE_QS500_NY8_LAMP
    uint32_t now_ms = sys_tick_1ms;

    if (s_ny8_core.frame_ready) {
        uint8_t frame_v = s_ny8_core.frame_latest;
        s_ny8_core.frame_ready = false;

        if (frame_v == s_ny8_core.last_decoded_frame) {
            if (s_ny8_core.stable_cnt < 3U) s_ny8_core.stable_cnt++;
        } else {
            s_ny8_core.last_decoded_frame = frame_v;
            s_ny8_core.stable_cnt = 1U;
        }

        /* 连续两帧一致才更新，降低单帧毛刺风险 */
        if (s_ny8_core.stable_cnt >= 2U) {
            g_ny8_lamp_data.left_turn = NY8_DAT_BitToBool(frame_v, NY8_DAT_LEFT_BIT);
            g_ny8_lamp_data.right_turn = NY8_DAT_BitToBool(frame_v, NY8_DAT_RIGHT_BIT);
            g_ny8_lamp_data.marker_light = NY8_DAT_BitToBool(frame_v, NY8_DAT_MARKER_BIT);
            g_ny8_lamp_data.fog_light = NY8_DAT_BitToBool(frame_v, NY8_DAT_FOG_BIT);
            g_ny8_lamp_data.headlight = NY8_DAT_BitToBool(frame_v, NY8_DAT_HEADLIGHT_BIT);
            g_ny8_lamp_data.valid = true;
            s_ny8_core.last_update_ms = now_ms;
        }
    }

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
