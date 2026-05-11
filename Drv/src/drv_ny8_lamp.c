#include "drv_ny8_lamp.h"
#include "sys_config.h"
#include "bsp_gpio.h"

#ifndef FEATURE_QS500_NY8_LAMP
#define FEATURE_QS500_NY8_LAMP         (0U)
#endif

#if FEATURE_QS500_NY8_LAMP
#ifndef NY8_SYNC_LOW_TICKS
#define NY8_SYNC_LOW_TICKS             (50U)
#endif
#ifndef NY8_SYNC_HIGH_TICKS
#define NY8_SYNC_HIGH_TICKS            (3U)
#endif
#ifndef NY8_BIT0_LOW_TICKS
#define NY8_BIT0_LOW_TICKS             (5U)
#endif
#ifndef NY8_BIT0_HIGH_TICKS
#define NY8_BIT0_HIGH_TICKS            (3U)
#endif
#ifndef NY8_BIT1_LOW_TICKS
#define NY8_BIT1_LOW_TICKS             (3U)
#endif
#ifndef NY8_BIT1_HIGH_TICKS
#define NY8_BIT1_HIGH_TICKS            (5U)
#endif

#ifndef NY8_CMD_LEFT_BIT
#define NY8_CMD_LEFT_BIT               (0U)
#endif
#ifndef NY8_CMD_RIGHT_BIT
#define NY8_CMD_RIGHT_BIT              (1U)
#endif
#ifndef NY8_CMD_MARKER_BIT
#define NY8_CMD_MARKER_BIT             (2U)
#endif
#ifndef NY8_CMD_FOG_BIT
#define NY8_CMD_FOG_BIT                (3U)
#endif
#ifndef NY8_CMD_HEADLIGHT_BIT
#define NY8_CMD_HEADLIGHT_BIT          (5U)
#endif
#ifndef NY8_CMD_UNUSED_BIT
#define NY8_CMD_UNUSED_BIT             (4U)
#endif
#ifndef NY8_CMD_ACTIVE_HIGH
#define NY8_CMD_ACTIVE_HIGH            (1U)
#endif

typedef enum {
    NY8_TX_SYNC_LOW = 0,
    NY8_TX_SYNC_HIGH,
    NY8_TX_BIT_LOW,
    NY8_TX_BIT_HIGH,
} NY8TxState_t;

static struct {
    uint8_t frame_pending;
    uint8_t frame_active;
    uint8_t bit_idx;
    uint8_t cur_bit;
    uint8_t ticks_left;
    uint8_t state;
    bool inited;
} s_ny8_tx = {0};

static void NY8_DAT_SetLevel(bool high)
{
    if (high) {
        std_gpio_set_pin(GPIO_NY8_DAT_PORT, GPIO_NY8_DAT_PIN);
    } else {
        std_gpio_reset_pin(GPIO_NY8_DAT_PORT, GPIO_NY8_DAT_PIN);
    }
}

static uint8_t NY8_CommandToFrame(const NY8Lamp_Data_t *cmd)
{
    uint8_t frame = 0U;
    bool bit_v;

    if (cmd == 0) return 0U;
    if (!cmd->valid) return 0U;

#if (NY8_CMD_ACTIVE_HIGH != 0U)
    bit_v = cmd->left_turn;
#else
    bit_v = !cmd->left_turn;
#endif
    if (bit_v) frame |= (uint8_t)(1U << NY8_CMD_LEFT_BIT);

#if (NY8_CMD_ACTIVE_HIGH != 0U)
    bit_v = cmd->right_turn;
#else
    bit_v = !cmd->right_turn;
#endif
    if (bit_v) frame |= (uint8_t)(1U << NY8_CMD_RIGHT_BIT);

#if (NY8_CMD_ACTIVE_HIGH != 0U)
    bit_v = cmd->marker_light;
#else
    bit_v = !cmd->marker_light;
#endif
    if (bit_v) frame |= (uint8_t)(1U << NY8_CMD_MARKER_BIT);

#if (NY8_CMD_ACTIVE_HIGH != 0U)
    bit_v = cmd->fog_light;
#else
    bit_v = !cmd->fog_light;
#endif
    if (bit_v) frame |= (uint8_t)(1U << NY8_CMD_FOG_BIT);

#if (NY8_CMD_ACTIVE_HIGH != 0U)
    bit_v = cmd->headlight;
#else
    bit_v = !cmd->headlight;
#endif
    if (bit_v) frame |= (uint8_t)(1U << NY8_CMD_HEADLIGHT_BIT);

    frame &= (uint8_t)(~(1U << NY8_CMD_UNUSED_BIT)); // bit4 固定 0
    return (uint8_t)(frame & 0x3FU);
}

#endif

NY8Lamp_Data_t g_ny8_lamp_data = {0};

void Drv_NY8_Lamp_SetState(bool left_turn, bool right_turn, bool marker_light, bool headlight, bool fog_light)
{
    g_ny8_lamp_data.left_turn = left_turn;
    g_ny8_lamp_data.right_turn = right_turn;
    g_ny8_lamp_data.marker_light = marker_light;
    g_ny8_lamp_data.headlight = headlight;
    g_ny8_lamp_data.fog_light = fog_light;
    g_ny8_lamp_data.valid = true;
}

void Drv_NY8_Lamp_Sampling_Handler(void)
{
#if FEATURE_QS500_NY8_LAMP
    if (!s_ny8_tx.inited) {
        s_ny8_tx.frame_pending = NY8_CommandToFrame(&g_ny8_lamp_data);
        s_ny8_tx.frame_active = s_ny8_tx.frame_pending;
        s_ny8_tx.bit_idx = 5U;
        s_ny8_tx.cur_bit = (uint8_t)((s_ny8_tx.frame_active >> 5U) & 0x01U);
        s_ny8_tx.state = NY8_TX_SYNC_LOW;
        s_ny8_tx.ticks_left = NY8_SYNC_LOW_TICKS;
        NY8_DAT_SetLevel(false);
        s_ny8_tx.inited = true;
        return;
    }

    if (s_ny8_tx.ticks_left > 0U) {
        s_ny8_tx.ticks_left--;
    }
    if (s_ny8_tx.ticks_left > 0U) return;

    switch ((NY8TxState_t)s_ny8_tx.state) {
        case NY8_TX_SYNC_LOW:
            NY8_DAT_SetLevel(true);
            s_ny8_tx.ticks_left = NY8_SYNC_HIGH_TICKS;
            s_ny8_tx.state = NY8_TX_SYNC_HIGH;
            break;

        case NY8_TX_SYNC_HIGH:
            s_ny8_tx.frame_active = s_ny8_tx.frame_pending;
            s_ny8_tx.bit_idx = 5U;
            s_ny8_tx.cur_bit = (uint8_t)((s_ny8_tx.frame_active >> s_ny8_tx.bit_idx) & 0x01U);
            NY8_DAT_SetLevel(false);
            s_ny8_tx.ticks_left = (s_ny8_tx.cur_bit != 0U) ? NY8_BIT1_LOW_TICKS : NY8_BIT0_LOW_TICKS;
            s_ny8_tx.state = NY8_TX_BIT_LOW;
            break;

        case NY8_TX_BIT_LOW:
            NY8_DAT_SetLevel(true);
            s_ny8_tx.ticks_left = (s_ny8_tx.cur_bit != 0U) ? NY8_BIT1_HIGH_TICKS : NY8_BIT0_HIGH_TICKS;
            s_ny8_tx.state = NY8_TX_BIT_HIGH;
            break;

        case NY8_TX_BIT_HIGH:
        default:
            if (s_ny8_tx.bit_idx == 0U) {
                NY8_DAT_SetLevel(false);
                s_ny8_tx.ticks_left = NY8_SYNC_LOW_TICKS;
                s_ny8_tx.state = NY8_TX_SYNC_LOW;
            } else {
                s_ny8_tx.bit_idx--;
                s_ny8_tx.cur_bit = (uint8_t)((s_ny8_tx.frame_active >> s_ny8_tx.bit_idx) & 0x01U);
                NY8_DAT_SetLevel(false);
                s_ny8_tx.ticks_left = (s_ny8_tx.cur_bit != 0U) ? NY8_BIT1_LOW_TICKS : NY8_BIT0_LOW_TICKS;
                s_ny8_tx.state = NY8_TX_BIT_LOW;
            }
            break;
    }
#endif
}

void Drv_NY8_Lamp_Decode_Task(void)
{
#if FEATURE_QS500_NY8_LAMP
    s_ny8_tx.frame_pending = NY8_CommandToFrame(&g_ny8_lamp_data);
#endif
}
