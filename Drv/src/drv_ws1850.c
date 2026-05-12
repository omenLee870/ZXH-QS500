#include "drv_ws1850.h"
#include "sys_config.h"
#include "bsp_gpio.h"

#include <string.h>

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
#ifndef WS1850_CARD_POLL_INTERVAL_MS
#define WS1850_CARD_POLL_INTERVAL_MS    (60U)
#endif
#ifndef WS1850_CARD_LOST_TIMEOUT_MS
#define WS1850_CARD_LOST_TIMEOUT_MS     (500U)
#endif
#ifndef WS1850_PROTOCOL_TYPE_A
#define WS1850_PROTOCOL_TYPE_A          (1U)
#endif
#ifndef WS1850_PROTOCOL_TYPE_B
#define WS1850_PROTOCOL_TYPE_B          (2U)
#endif
#ifndef WS1850_PROTOCOL_SELECT
#define WS1850_PROTOCOL_SELECT          WS1850_PROTOCOL_TYPE_A
#endif
#endif

#if FEATURE_QS500_NFC_WS1850
#if (WS1850_PROTOCOL_SELECT != WS1850_PROTOCOL_TYPE_A) && \
    (WS1850_PROTOCOL_SELECT != WS1850_PROTOCOL_TYPE_B)
#error "Invalid WS1850_PROTOCOL_SELECT, use WS1850_PROTOCOL_TYPE_A or WS1850_PROTOCOL_TYPE_B."
#endif
#endif

#define WS1850_BIT0                     (0x01U)
#define WS1850_BIT1                     (0x02U)
#define WS1850_BIT2                     (0x04U)
#define WS1850_BIT3                     (0x08U)
#define WS1850_BIT4                     (0x10U)
#define WS1850_BIT5                     (0x20U)
#define WS1850_BIT6                     (0x40U)
#define WS1850_BIT7                     (0x80U)

#define WS1850_I2C_ADDR_WRITE           (0x50U)
#define WS1850_I2C_ADDR_READ            (0x51U)

#define WS1850_REG_COMMAND              (0x01U)
#define WS1850_REG_COMIEN               (0x02U)
#define WS1850_REG_COMIRQ               (0x04U)
#define WS1850_REG_DIVIRQ               (0x05U)
#define WS1850_REG_ERROR                (0x06U)
#define WS1850_REG_STATUS2              (0x08U)
#define WS1850_REG_FIFO_DATA            (0x09U)
#define WS1850_REG_FIFO_LEVEL           (0x0AU)
#define WS1850_REG_CONTROL              (0x0CU)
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
#define WS1850_REG_TMODE                (0x2AU)
#define WS1850_REG_TPRESCALER           (0x2BU)
#define WS1850_REG_TRELOAD_H            (0x2CU)
#define WS1850_REG_TRELOAD_L            (0x2DU)
#define WS1850_REG_AUTO_TEST            (0x36U)
#define WS1850_REG_VERSION              (0x37U)

#define WS1850_CMD_IDLE                 (0x00U)
#define WS1850_CMD_TRANSCEIVE           (0x0CU)
#define WS1850_CMD_RESET_PHASE          (0x0FU)

#define WS1850_VERSION_S                (0x15U)
#define WS1850_VERSION_T                (0x18U)

#define WS1850_IRQ_TXI                  (WS1850_BIT6)
#define WS1850_IRQ_RXI                  (WS1850_BIT5)
#define WS1850_IRQ_IDLE                 (WS1850_BIT4)
#define WS1850_IRQ_ERRI                 (WS1850_BIT1)
#define WS1850_IRQ_TIMER                (WS1850_BIT0)
#define WS1850_IRQ_LOALERT              (WS1850_BIT2)
#define WS1850_IRQ_HIALERT              (WS1850_BIT3)

#define WS1850_ERR_COLL                 (WS1850_BIT3)
#define WS1850_ERR_CRC                  (WS1850_BIT2)
#define WS1850_ERR_PARITY               (WS1850_BIT1)
#define WS1850_ERR_PROTOCOL             (WS1850_BIT0)

/* Type A */
#define WS1850_PICC_REQALL              (0x52U)
#define WS1850_PICC_ANTICOLL1           (0x93U)
#define WS1850_PICC_SELECT1             (0x70U)

/* Type B */
#define WS1850_ISO14443B_ANTICOLLISION  (0x05U)
#define WS1850_ISO14443B_ATTRIB         (0x1DU)
#define WS1850_ISO14443B_FSDI           (8U)

#define WS1850_PROTO_NONE               (0U)
#define WS1850_PROTO_TYPEA              (1U)
#define WS1850_PROTO_TYPEB              (2U)

typedef enum {
    WS1850_ERR_NONE = 0,
    WS1850_ERR_NACK = 1,
    WS1850_ERR_PARAM = 2,
    WS1850_ERR_VERSION = 3,
    WS1850_ERR_CONFIG = 4,
    WS1850_ERR_PROTO = 5
} WS1850_Error_t;

typedef enum {
    WS1850_PROTO_OK = 0,
    WS1850_PROTO_ERR = 2,
    WS1850_PROTO_NOTAG = 3,
    WS1850_PROTO_COLL = 4,
    WS1850_PROTO_INTEGRITY = 5,
    WS1850_PROTO_OVERFLOW = 6
} WS1850_ProtoStatus_t;

WS1850_Status_t g_ws1850_status = {0};
WS1850_CardInfo_t g_ws1850_card_info = {0};
extern volatile uint32_t sys_tick_1ms;

#if FEATURE_QS500_NFC_WS1850
static uint32_t s_last_link_poll_ms = 0U;
static uint32_t s_last_card_poll_ms = 0U;
#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_B)
static uint8_t s_fwi = 4U;
#endif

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

static bool WS1850_SetBitMask(uint8_t reg_addr, uint8_t mask)
{
    uint8_t reg_val = 0U;
    if (!Drv_WS1850_ReadReg(reg_addr, &reg_val)) return false;
    reg_val |= mask;
    return Drv_WS1850_WriteReg(reg_addr, reg_val);
}

static bool WS1850_ClearBitMask(uint8_t reg_addr, uint8_t mask)
{
    uint8_t reg_val = 0U;
    if (!Drv_WS1850_ReadReg(reg_addr, &reg_val)) return false;
    reg_val = (uint8_t)(reg_val & (uint8_t)(~mask));
    return Drv_WS1850_WriteReg(reg_addr, reg_val);
}

static bool WS1850_SetTmo(uint8_t fwi)
{
    const uint16_t tp_fwt_302us = 2048U;
    uint16_t treload = (uint16_t)(1U << (fwi & 0x0FU));

    if (!Drv_WS1850_WriteReg(WS1850_REG_TPRESCALER, (uint8_t)(tp_fwt_302us & 0xFFU))) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TMODE, (uint8_t)(WS1850_BIT7 | ((tp_fwt_302us >> 8) & 0xFFU)))) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TRELOAD_L, (uint8_t)(treload & 0xFFU))) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TRELOAD_H, (uint8_t)((treload >> 8) & 0xFFU))) return false;
    return true;
}

static void WS1850_ResetCardInfo(void)
{
    g_ws1850_card_info.present = false;
    g_ws1850_card_info.protocol = WS1850_PROTO_NONE;
    g_ws1850_card_info.atqb_len = 0U;
    g_ws1850_card_info.uid_len = 0U;
    g_ws1850_card_info.last_seen_ms = 0U;
    g_ws1850_card_info.last_proto_status = (uint8_t)WS1850_PROTO_NOTAG;
    memset(g_ws1850_card_info.atqb, 0, sizeof(g_ws1850_card_info.atqb));
    memset(g_ws1850_card_info.uid, 0, sizeof(g_ws1850_card_info.uid));
}

static bool WS1850_AntennaOn(void)
{
    uint8_t val = 0U;
    if (!Drv_WS1850_ReadReg(WS1850_REG_TX_CONTROL, &val)) return false;
    val |= 0x03U;
    return Drv_WS1850_WriteReg(WS1850_REG_TX_CONTROL, val);
}

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_A)
static bool WS1850_ConfigTypeA(void)
{
    if (!WS1850_ClearBitMask(WS1850_REG_STATUS2, WS1850_BIT3)) return false;
    if (!WS1850_ClearBitMask(WS1850_REG_COMIEN, WS1850_BIT7)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_MODE, 0x3DU)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_RX_SEL, 0x86U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_RF_CFG, 0x58U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TX_ASK, 0x40U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_TX_MODE, 0x00U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_RX_MODE, 0x00U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, 0x00U)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_GSN, WS1850_CFG_GSN)) return false;
    if (!Drv_WS1850_WriteReg(WS1850_REG_CWGSP, WS1850_CFG_CWGSP)) return false;
    if (!WS1850_SetTmo(4U)) return false;
    return WS1850_AntennaOn();
}
#else
static bool WS1850_ConfigTypeB(void)
{
    if (!Drv_WS1850_WriteReg(WS1850_REG_STATUS2, 0x00U)) return false;
    if (!WS1850_ClearBitMask(WS1850_REG_COMIEN, WS1850_BIT7)) return false;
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
    if (!WS1850_SetTmo(5U)) return false;
    return WS1850_AntennaOn();
}
#endif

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

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_A)
    if (!WS1850_ConfigTypeA()) return false;
#else
    if (!WS1850_ConfigTypeB()) return false;
#endif

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_B)
    s_fwi = 4U;
#endif
    WS1850_ResetCardInfo();
    WS1850_SetError(WS1850_ERR_NONE);
    return true;
}

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_A)
static void WS1850_CalcCrcA(const uint8_t *buf, uint8_t len, uint8_t *crc_l, uint8_t *crc_h)
{
    uint16_t crc = 0x6363U;

    for (uint8_t i = 0U; i < len; i++) {
        uint8_t d = (uint8_t)(buf[i] ^ (uint8_t)(crc & 0x00FFU));
        d ^= (uint8_t)(d << 4U);
        crc = (uint16_t)((crc >> 8U) ^ ((uint16_t)d << 8U) ^ ((uint16_t)d << 3U) ^ ((uint16_t)d >> 4U));
    }
    *crc_l = (uint8_t)(crc & 0xFFU);
    *crc_h = (uint8_t)((crc >> 8U) & 0xFFU);
}
#endif

static WS1850_ProtoStatus_t WS1850_TransceiveEx(const uint8_t *tx_buf,
                                                uint8_t tx_len,
                                                uint8_t tx_last_bits,
                                                uint8_t *rx_buf,
                                                uint8_t *rx_len,
                                                uint16_t *rx_bits)
{
    uint8_t irq = 0U;
    uint8_t err = 0U;
    uint8_t fifo_len = 0U;
    uint8_t ctrl = 0U;
    bool irq_hit = false;
    uint8_t bit_framing = (uint8_t)(tx_last_bits & 0x07U);

    if ((tx_buf == NULL) || (tx_len == 0U) || (rx_buf == NULL) || (rx_len == NULL) || (*rx_len == 0U)) {
        return WS1850_PROTO_ERR;
    }

    if (!Drv_WS1850_WriteReg(WS1850_REG_COMMAND, WS1850_CMD_IDLE)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_COMIEN, (uint8_t)(WS1850_BIT7 | WS1850_IRQ_TXI | WS1850_IRQ_RXI | WS1850_IRQ_IDLE | WS1850_IRQ_TIMER | WS1850_IRQ_LOALERT | WS1850_IRQ_HIALERT | WS1850_IRQ_ERRI))) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_COMIRQ, 0x7FU)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_DIVIRQ, 0x7FU)) return WS1850_PROTO_ERR;
    if (!WS1850_SetBitMask(WS1850_REG_FIFO_LEVEL, WS1850_BIT7)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, bit_framing)) return WS1850_PROTO_ERR;

    for (uint8_t i = 0U; i < tx_len; i++) {
        if (!Drv_WS1850_WriteReg(WS1850_REG_FIFO_DATA, tx_buf[i])) return WS1850_PROTO_ERR;
    }

    if (!Drv_WS1850_WriteReg(WS1850_REG_COMMAND, WS1850_CMD_TRANSCEIVE)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, (uint8_t)(bit_framing | WS1850_BIT7))) return WS1850_PROTO_ERR;

    for (uint16_t wait = 0U; wait < 3000U; wait++) {
        if (!Drv_WS1850_ReadReg(WS1850_REG_COMIRQ, &irq)) return WS1850_PROTO_ERR;
        if ((irq & (WS1850_IRQ_RXI | WS1850_IRQ_IDLE | WS1850_IRQ_TIMER | WS1850_IRQ_ERRI)) != 0U) {
            irq_hit = true;
            break;
        }
        std_delayus(20U);
    }

    (void)Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, bit_framing);

    if (!irq_hit) {
        return WS1850_PROTO_ERR;
    }

    if ((irq & WS1850_IRQ_TIMER) != 0U) {
        return WS1850_PROTO_NOTAG;
    }

    if (!Drv_WS1850_ReadReg(WS1850_REG_ERROR, &err)) return WS1850_PROTO_ERR;
    if ((err & WS1850_ERR_COLL) != 0U) return WS1850_PROTO_COLL;
    if ((err & (WS1850_ERR_CRC | WS1850_ERR_PARITY | WS1850_ERR_PROTOCOL)) != 0U) {
        return WS1850_PROTO_INTEGRITY;
    }

    if (!Drv_WS1850_ReadReg(WS1850_REG_FIFO_LEVEL, &fifo_len)) return WS1850_PROTO_ERR;
    if (fifo_len > *rx_len) {
        return WS1850_PROTO_OVERFLOW;
    }

    for (uint8_t i = 0U; i < fifo_len; i++) {
        if (!Drv_WS1850_ReadReg(WS1850_REG_FIFO_DATA, &rx_buf[i])) return WS1850_PROTO_ERR;
    }

    *rx_len = fifo_len;
    if (rx_bits != NULL) {
        if (!Drv_WS1850_ReadReg(WS1850_REG_CONTROL, &ctrl)) return WS1850_PROTO_ERR;
        {
            uint8_t last_bits = (uint8_t)(ctrl & 0x07U);
            if ((last_bits != 0U) && (fifo_len > 0U)) {
                *rx_bits = (uint16_t)(((uint16_t)(fifo_len - 1U) * 8U) + last_bits);
            } else {
                *rx_bits = (uint16_t)((uint16_t)fifo_len * 8U);
            }
        }
    }

    return WS1850_PROTO_OK;
}

static WS1850_ProtoStatus_t WS1850_Transceive(const uint8_t *tx_buf,
                                              uint8_t tx_len,
                                              uint8_t *rx_buf,
                                              uint8_t *rx_len,
                                              uint16_t *rx_bits)
{
    return WS1850_TransceiveEx(tx_buf, tx_len, 0U, rx_buf, rx_len, rx_bits);
}

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_A)
static WS1850_ProtoStatus_t WS1850_RequestA(uint8_t atqa[2])
{
    uint8_t tx = WS1850_PICC_REQALL;
    uint8_t rx_buf[4] = {0};
    uint8_t rx_len = (uint8_t)sizeof(rx_buf);
    uint16_t rx_bits = 0U;
    WS1850_ProtoStatus_t st;

    if (!WS1850_ConfigTypeA()) return WS1850_PROTO_ERR;
    st = WS1850_TransceiveEx(&tx, 1U, 7U, rx_buf, &rx_len, &rx_bits);
    if (st != WS1850_PROTO_OK) return st;
    if ((rx_bits != 16U) || (rx_len < 2U)) return WS1850_PROTO_ERR;
    atqa[0] = rx_buf[0];
    atqa[1] = rx_buf[1];
    return WS1850_PROTO_OK;
}

static WS1850_ProtoStatus_t WS1850_AnticollA(uint8_t uid_out[4], uint8_t *bcc_out)
{
    uint8_t tx[2] = {WS1850_PICC_ANTICOLL1, 0x20U};
    uint8_t rx_buf[8] = {0};
    uint8_t rx_len = (uint8_t)sizeof(rx_buf);
    uint16_t rx_bits = 0U;
    WS1850_ProtoStatus_t st;
    uint8_t bcc_calc;

    st = WS1850_Transceive(tx, 2U, rx_buf, &rx_len, &rx_bits);
    if (st != WS1850_PROTO_OK) return st;
    if (rx_len < 5U) return WS1850_PROTO_ERR;

    bcc_calc = (uint8_t)(rx_buf[0] ^ rx_buf[1] ^ rx_buf[2] ^ rx_buf[3]);
    if (bcc_calc != rx_buf[4]) return WS1850_PROTO_INTEGRITY;

    uid_out[0] = rx_buf[0];
    uid_out[1] = rx_buf[1];
    uid_out[2] = rx_buf[2];
    uid_out[3] = rx_buf[3];
    *bcc_out = rx_buf[4];
    return WS1850_PROTO_OK;
}

static WS1850_ProtoStatus_t WS1850_SelectA(const uint8_t uid[4], uint8_t bcc)
{
    uint8_t tx[9];
    uint8_t rx[4] = {0};
    uint8_t rx_len = (uint8_t)sizeof(rx);
    uint16_t rx_bits = 0U;
    WS1850_ProtoStatus_t st;

    tx[0] = WS1850_PICC_ANTICOLL1;
    tx[1] = WS1850_PICC_SELECT1;
    tx[2] = uid[0];
    tx[3] = uid[1];
    tx[4] = uid[2];
    tx[5] = uid[3];
    tx[6] = bcc;
    WS1850_CalcCrcA(tx, 7U, &tx[7], &tx[8]);

    st = WS1850_Transceive(tx, 9U, rx, &rx_len, &rx_bits);
    if (st != WS1850_PROTO_OK) return st;
    if (rx_bits < 8U) return WS1850_PROTO_ERR;
    return WS1850_PROTO_OK;
}

static WS1850_ProtoStatus_t WS1850_ReadTypeA(uint8_t *uid, uint8_t *uid_len)
{
    uint8_t atqa[2] = {0};
    uint8_t uid4[4] = {0};
    uint8_t bcc = 0U;
    WS1850_ProtoStatus_t st;

    if ((uid == NULL) || (uid_len == NULL) || (*uid_len < 4U)) return WS1850_PROTO_ERR;

    st = WS1850_RequestA(atqa);
    if (st != WS1850_PROTO_OK) return st;

    st = WS1850_AnticollA(uid4, &bcc);
    if (st != WS1850_PROTO_OK) return st;

    st = WS1850_SelectA(uid4, bcc);
    if (st != WS1850_PROTO_OK) return st;

    uid[0] = uid4[0];
    uid[1] = uid4[1];
    uid[2] = uid4[2];
    uid[3] = uid4[3];
    *uid_len = 4U;
    return WS1850_PROTO_OK;
}

#else
static WS1850_ProtoStatus_t WS1850_RequestB(uint8_t req_code, uint8_t afi, uint8_t n_slot, uint8_t *atqb, uint8_t *atqb_len)
{
    uint8_t frame[3];
    uint16_t rx_bits = 0U;
    WS1850_ProtoStatus_t st;

    if ((atqb == NULL) || (atqb_len == NULL) || (*atqb_len < 12U)) return WS1850_PROTO_ERR;
    if (!WS1850_SetTmo(5U)) return WS1850_PROTO_ERR;

    frame[0] = WS1850_ISO14443B_ANTICOLLISION;
    frame[1] = afi;
    frame[2] = (uint8_t)((req_code & 0x08U) | (n_slot & 0x07U));

    st = WS1850_Transceive(frame, 3U, atqb, atqb_len, &rx_bits);
    if ((st == WS1850_PROTO_OK) && (rx_bits < 96U)) return WS1850_PROTO_ERR;
    if ((st == WS1850_PROTO_OK) && (*atqb_len > 11U)) {
        s_fwi = (uint8_t)((atqb[11] >> 4U) & 0x0FU);
        (void)WS1850_SetTmo(s_fwi);
    }
    return st;
}

static WS1850_ProtoStatus_t WS1850_AttribB(const uint8_t *atqb, uint8_t atqb_len)
{
    uint8_t frame[9];
    uint8_t ans_len = 4U;
    uint16_t rx_bits = 0U;

    if ((atqb == NULL) || (atqb_len < 5U)) return WS1850_PROTO_ERR;
    if (!WS1850_SetTmo(s_fwi)) return WS1850_PROTO_ERR;
    if (!WS1850_SetBitMask(WS1850_REG_TYPEB, (uint8_t)(WS1850_BIT7 | WS1850_BIT6))) return WS1850_PROTO_ERR;

    frame[0] = WS1850_ISO14443B_ATTRIB;
    frame[1] = atqb[1];
    frame[2] = atqb[2];
    frame[3] = atqb[3];
    frame[4] = atqb[4];
    frame[5] = 0x00U;
    frame[6] = (uint8_t)(WS1850_ISO14443B_FSDI & 0x0FU);
    frame[7] = 0x01U;
    frame[8] = 0x00U;

    return WS1850_Transceive(frame, 9U, frame, &ans_len, &rx_bits);
}

static WS1850_ProtoStatus_t WS1850_GetIdCardNum(uint8_t *uid, uint8_t *uid_len)
{
    uint8_t frame[5] = {0x00U, 0x36U, 0x00U, 0x00U, 0x08U};
    uint16_t rx_bits = 0U;
    WS1850_ProtoStatus_t st;

    if ((uid == NULL) || (uid_len == NULL) || (*uid_len < 8U)) return WS1850_PROTO_ERR;
    st = WS1850_Transceive(frame, 5U, uid, uid_len, &rx_bits);
    if ((st == WS1850_PROTO_OK) && (*uid_len < 8U)) return WS1850_PROTO_ERR;
    return st;
}

static WS1850_ProtoStatus_t WS1850_ReadTypeB(uint8_t *uid, uint8_t *uid_len, uint8_t *atqb, uint8_t *atqb_len)
{
    WS1850_ProtoStatus_t st;

    if ((uid == NULL) || (uid_len == NULL) || (atqb == NULL) || (atqb_len == NULL)) return WS1850_PROTO_ERR;
    if (!WS1850_ConfigTypeB()) return WS1850_PROTO_ERR;

    st = WS1850_RequestB(0x08U, 0x00U, 0U, atqb, atqb_len);
    if (st != WS1850_PROTO_OK) return st;
    st = WS1850_AttribB(atqb, *atqb_len);
    if (st != WS1850_PROTO_OK) return st;
    st = WS1850_GetIdCardNum(uid, uid_len);
    return st;
}

#endif
static void WS1850_SetCardDetected(uint32_t now_ms,
                                   uint8_t protocol,
                                   const uint8_t *uid,
                                   uint8_t uid_len,
                                   const uint8_t *atqb,
                                   uint8_t atqb_len,
                                   WS1850_ProtoStatus_t proto_st)
{
    g_ws1850_card_info.present = true;
    g_ws1850_card_info.protocol = protocol;
    g_ws1850_card_info.uid_len = uid_len;
    memcpy(g_ws1850_card_info.uid, uid, uid_len);

    if ((atqb != NULL) && (atqb_len > 0U)) {
        g_ws1850_card_info.atqb_len = atqb_len;
        memcpy(g_ws1850_card_info.atqb, atqb, atqb_len);
    } else {
        g_ws1850_card_info.atqb_len = 0U;
        memset(g_ws1850_card_info.atqb, 0, sizeof(g_ws1850_card_info.atqb));
    }

    g_ws1850_card_info.last_proto_status = (uint8_t)proto_st;
    g_ws1850_card_info.last_seen_ms = now_ms;
}

static void WS1850_CardPollStep(uint32_t now_ms)
{
    WS1850_ProtoStatus_t st = WS1850_PROTO_NOTAG;
    uint8_t uid_tmp[10] = {0};
    uint8_t uid_len = 0U;
#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_B)
    uint8_t atqb_tmp[16] = {0};
    uint8_t atqb_len = 0U;
#endif

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_A)
    uid_len = 10U;
    st = WS1850_ReadTypeA(uid_tmp, &uid_len);
    if (st == WS1850_PROTO_OK) {
        WS1850_SetCardDetected(now_ms, WS1850_PROTO_TYPEA, uid_tmp, uid_len, NULL, 0U, st);
        return;
    }
#else
    uid_len = 10U;
    atqb_len = 16U;
    st = WS1850_ReadTypeB(uid_tmp, &uid_len, atqb_tmp, &atqb_len);
    if (st == WS1850_PROTO_OK) {
        WS1850_SetCardDetected(now_ms, WS1850_PROTO_TYPEB, uid_tmp, uid_len, atqb_tmp, atqb_len, st);
        return;
    }
#endif

    g_ws1850_card_info.last_proto_status = (uint8_t)st;

    if (g_ws1850_card_info.present && ((now_ms - g_ws1850_card_info.last_seen_ms) > WS1850_CARD_LOST_TIMEOUT_MS)) {
        g_ws1850_card_info.present = false;
        g_ws1850_card_info.protocol = WS1850_PROTO_NONE;
        g_ws1850_card_info.uid_len = 0U;
        g_ws1850_card_info.atqb_len = 0U;
    }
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
    WS1850_ResetCardInfo();

    if (WS1850_ResetAndConfigure()) {
        g_ws1850_status.initialized = true;
        g_ws1850_status.online = true;
        s_last_link_poll_ms = sys_tick_1ms;
        s_last_card_poll_ms = sys_tick_1ms;
    } else {
        g_ws1850_status.initialized = false;
        g_ws1850_status.online = false;
        WS1850_SetError(WS1850_ERR_CONFIG);
    }
#else
    memset(&g_ws1850_card_info, 0, sizeof(g_ws1850_card_info));
    g_ws1850_card_info.protocol = WS1850_PROTO_NONE;
    g_ws1850_card_info.last_proto_status = (uint8_t)WS1850_PROTO_NOTAG;
#endif
}

void Drv_WS1850_Task(void)
{
#if FEATURE_QS500_NFC_WS1850
    uint32_t now_ms = sys_tick_1ms;
    uint8_t version = 0U;

    if ((now_ms - s_last_link_poll_ms) >= WS1850_POLL_INTERVAL_MS) {
        s_last_link_poll_ms = now_ms;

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
        } else {
            g_ws1850_status.online = false;
            g_ws1850_status.initialized = false;
            WS1850_ResetCardInfo();
            if (!WS1850_ResetAndConfigure()) {
                WS1850_SetError(WS1850_ERR_CONFIG);
                return;
            }
            g_ws1850_status.initialized = true;
            g_ws1850_status.online = true;
        }
    }

    if (!g_ws1850_status.initialized || !g_ws1850_status.online) return;

    if ((now_ms - s_last_card_poll_ms) >= WS1850_CARD_POLL_INTERVAL_MS) {
        s_last_card_poll_ms = now_ms;
        WS1850_CardPollStep(now_ms);
    }
#endif
}
