#include "drv_ws1850.h"
#include "sys_config.h"
#include "bsp_gpio.h"

#ifndef FEATURE_QS500_NFC_WS1850
#define FEATURE_QS500_NFC_WS1850        (0U)
#endif

#if FEATURE_QS500_NFC_WS1850
#ifndef WS1850_I2C_DELAY_US
#define WS1850_I2C_DELAY_US             (2U)
#endif
#ifndef WS1850_RESET_LOW_MS
#define WS1850_RESET_LOW_MS             (1U)
#endif
#ifndef WS1850_RESET_RECOVER_MS
#define WS1850_RESET_RECOVER_MS         (5U)
#endif
#ifndef WS1850_POLL_INTERVAL_MS
#define WS1850_POLL_INTERVAL_MS         (200U)
#endif
#ifndef WS1850_CFG_GSN
#define WS1850_CFG_GSN                  (0x88U)
#endif
#ifndef WS1850_CFG_CWGSP
#define WS1850_CFG_CWGSP                (0x20U)
#endif
#endif

#define WS1850_I2C_ADDR_WRITE           (0x50U)
#define WS1850_I2C_ADDR_READ            (0x51U)

#define WS1850_REG_COMMAND              (0x01U)
#define WS1850_REG_STATUS2              (0x08U)
#define WS1850_REG_BIT_FRAMING          (0x0DU)
#define WS1850_REG_MODE                 (0x11U)
#define WS1850_REG_TX_MODE              (0x12U)
#define WS1850_REG_RX_MODE              (0x13U)
#define WS1850_REG_TX_CONTROL           (0x14U)
#define WS1850_REG_TX_ASK               (0x15U)
#define WS1850_REG_RX_SEL               (0x17U)
#define WS1850_REG_TYPEB                (0x1EU)
#define WS1850_REG_RF_CFG               (0x26U)
#define WS1850_REG_GSN                  (0x27U)
#define WS1850_REG_CWGSP                (0x28U)
#define WS1850_REG_MOD_GSP              (0x29U)
#define WS1850_REG_AUTO_TEST            (0x36U)
#define WS1850_REG_VERSION              (0x37U)

#define WS1850_CMD_RESET_PHASE          (0x0FU)
#define WS1850_VERSION_S                (0x15U)
#define WS1850_VERSION_T                (0x18U)

typedef enum {
    WS1850_ERR_NONE = 0,
    WS1850_ERR_NACK = 1,
    WS1850_ERR_PARAM = 2,
    WS1850_ERR_VERSION = 3,
    WS1850_ERR_CONFIG = 4
} WS1850_Error_t;

WS1850_Status_t g_ws1850_status = {0};
extern volatile uint32_t sys_tick_1ms;

#if FEATURE_QS500_NFC_WS1850
static uint32_t s_last_poll_ms = 0U;

static void WS1850_I2C_Delay(void)
{
    std_delayus(WS1850_I2C_DELAY_US);
}

static void WS1850_SCL_High(void) { std_gpio_set_pin(GPIO_NFC_SCL_PORT, GPIO_NFC_SCL_PIN); }
static void WS1850_SCL_Low(void) { std_gpio_reset_pin(GPIO_NFC_SCL_PORT, GPIO_NFC_SCL_PIN); }
static void WS1850_SDA_High(void) { std_gpio_set_pin(GPIO_NFC_SDA_PORT, GPIO_NFC_SDA_PIN); }
static void WS1850_SDA_Low(void) { std_gpio_reset_pin(GPIO_NFC_SDA_PORT, GPIO_NFC_SDA_PIN); }
static bool WS1850_SDA_Read(void) { return std_gpio_get_input_pin(GPIO_NFC_SDA_PORT, GPIO_NFC_SDA_PIN); }

static void WS1850_I2C_Start(void)
{
    WS1850_SDA_High();
    WS1850_SCL_High();
    WS1850_I2C_Delay();
    WS1850_SDA_Low();
    WS1850_I2C_Delay();
    WS1850_SCL_Low();
    WS1850_I2C_Delay();
}

static void WS1850_I2C_Stop(void)
{
    WS1850_SDA_Low();
    WS1850_I2C_Delay();
    WS1850_SCL_High();
    WS1850_I2C_Delay();
    WS1850_SDA_High();
    WS1850_I2C_Delay();
}

static bool WS1850_I2C_WriteByte(uint8_t tx_data)
{
    for (uint8_t bit = 0U; bit < 8U; bit++) {
        if ((tx_data & 0x80U) != 0U) {
            WS1850_SDA_High();
        } else {
            WS1850_SDA_Low();
        }
        tx_data <<= 1U;
        WS1850_I2C_Delay();
        WS1850_SCL_High();
        WS1850_I2C_Delay();
        WS1850_SCL_Low();
    }

    WS1850_SDA_High();
    WS1850_I2C_Delay();
    WS1850_SCL_High();
    WS1850_I2C_Delay();
    if (WS1850_SDA_Read()) {
        WS1850_SCL_Low();
        return false;
    }
    WS1850_SCL_Low();
    return true;
}

static uint8_t WS1850_I2C_ReadByte(bool send_ack)
{
    uint8_t rx_data = 0U;

    WS1850_SDA_High();
    for (uint8_t bit = 0U; bit < 8U; bit++) {
        WS1850_I2C_Delay();
        WS1850_SCL_High();
        rx_data <<= 1U;
        if (WS1850_SDA_Read()) {
            rx_data |= 0x01U;
        }
        WS1850_I2C_Delay();
        WS1850_SCL_Low();
    }

    if (send_ack) {
        WS1850_SDA_Low();
    } else {
        WS1850_SDA_High();
    }
    WS1850_I2C_Delay();
    WS1850_SCL_High();
    WS1850_I2C_Delay();
    WS1850_SCL_Low();
    WS1850_SDA_High();

    return rx_data;
}

static void WS1850_SetError(WS1850_Error_t err_code)
{
    g_ws1850_status.last_error = (uint8_t)err_code;
}

static bool WS1850_IsVersionOk(uint8_t version)
{
    return (version == WS1850_VERSION_S) || (version == WS1850_VERSION_T);
}

static bool WS1850_ResetAndConfigure(void)
{
    uint8_t val = 0U;

    std_gpio_reset_pin(GPIO_NFC_RST_PORT, GPIO_NFC_RST_PIN);
    std_delayms(WS1850_RESET_LOW_MS);
    std_gpio_set_pin(GPIO_NFC_RST_PORT, GPIO_NFC_RST_PIN);
    std_delayms(WS1850_RESET_RECOVER_MS);

    if (!Drv_WS1850_WriteReg(WS1850_REG_COMMAND, WS1850_CMD_RESET_PHASE)) {
        WS1850_SetError(WS1850_ERR_NACK);
        return false;
    }
    std_delayms(2U);

    if (!Drv_WS1850_ReadReg(WS1850_REG_VERSION, &val) || !WS1850_IsVersionOk(val)) {
        WS1850_SetError(WS1850_ERR_VERSION);
        return false;
    }
    g_ws1850_status.version = val;

    if (!Drv_WS1850_WriteReg(WS1850_REG_STATUS2, 0x00U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_MODE, 0x3FU)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_RX_SEL, 0x85U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_RF_CFG, 0x58U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_GSN, WS1850_CFG_GSN)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_CWGSP, WS1850_CFG_CWGSP)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_MOD_GSP, 0x12U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_AUTO_TEST, 0x00U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TX_ASK, 0x00U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TYPEB, 0x13U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TX_MODE, 0x83U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_RX_MODE, 0x83U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, 0x00U)) return false;

    if (!Drv_WS1850_ReadReg(WS1850_REG_TX_CONTROL, &val)) return false;
    val |= 0x03U;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TX_CONTROL, val)) return false;

    WS1850_SetError(WS1850_ERR_NONE);
    return true;
}
#endif

bool Drv_WS1850_WriteReg(uint8_t reg_addr, uint8_t reg_val)
{
#if FEATURE_QS500_NFC_WS1850
    WS1850_I2C_Start();
    if (!WS1850_I2C_WriteByte(WS1850_I2C_ADDR_WRITE)) goto write_fail;
    if (!WS1850_I2C_WriteByte(reg_addr)) goto write_fail;
    if (!WS1850_I2C_WriteByte(reg_val)) goto write_fail;
    WS1850_I2C_Stop();
    g_ws1850_status.ok_count++;
    return true;

write_fail:
    WS1850_I2C_Stop();
    g_ws1850_status.err_count++;
    WS1850_SetError(WS1850_ERR_NACK);
    return false;
#else
    (void)reg_addr;
    (void)reg_val;
    return false;
#endif
}

bool Drv_WS1850_ReadReg(uint8_t reg_addr, uint8_t *reg_val)
{
#if FEATURE_QS500_NFC_WS1850
    if (reg_val == NULL) {
        WS1850_SetError(WS1850_ERR_PARAM);
        return false;
    }

    WS1850_I2C_Start();
    if (!WS1850_I2C_WriteByte(WS1850_I2C_ADDR_WRITE)) goto read_fail;
    if (!WS1850_I2C_WriteByte(reg_addr)) goto read_fail;

    WS1850_I2C_Start();
    if (!WS1850_I2C_WriteByte(WS1850_I2C_ADDR_READ)) goto read_fail;

    *reg_val = WS1850_I2C_ReadByte(false);
    WS1850_I2C_Stop();
    g_ws1850_status.ok_count++;
    return true;

read_fail:
    WS1850_I2C_Stop();
    g_ws1850_status.err_count++;
    WS1850_SetError(WS1850_ERR_NACK);
    return false;
#else
    (void)reg_addr;
    (void)reg_val;
    return false;
#endif
}

void Drv_WS1850_Init(void)
{
#if FEATURE_QS500_NFC_WS1850
    g_ws1850_status.initialized = false;
    g_ws1850_status.online = false;
    g_ws1850_status.version = 0U;
    g_ws1850_status.last_error = 0U;
    g_ws1850_status.ok_count = 0U;
    g_ws1850_status.err_count = 0U;

    if (WS1850_ResetAndConfigure()) {
        g_ws1850_status.initialized = true;
        g_ws1850_status.online = true;
        s_last_poll_ms = sys_tick_1ms;
    } else {
        g_ws1850_status.initialized = false;
        g_ws1850_status.online = false;
        WS1850_SetError(WS1850_ERR_CONFIG);
    }
#endif
}

void Drv_WS1850_Task(void)
{
#if FEATURE_QS500_NFC_WS1850
    uint32_t now_ms = sys_tick_1ms;
    uint8_t version = 0U;

    if ((now_ms - s_last_poll_ms) < WS1850_POLL_INTERVAL_MS) {
        return;
    }
    s_last_poll_ms = now_ms;

    if (Drv_WS1850_ReadReg(WS1850_REG_VERSION, &version) && WS1850_IsVersionOk(version)) {
        g_ws1850_status.version = version;
        g_ws1850_status.online = true;
        if (!g_ws1850_status.initialized) {
            if (WS1850_ResetAndConfigure()) {
                g_ws1850_status.initialized = true;
                g_ws1850_status.online = true;
            }
        }
        WS1850_SetError(WS1850_ERR_NONE);
        return;
    }

    g_ws1850_status.online = false;
    g_ws1850_status.initialized = false;
    (void)WS1850_ResetAndConfigure();
#endif
}
