/**
 * @file drv_ws1850.c
 * @brief WS1850 NFC 读卡芯片驱动。
 *
 * 本文件按三层组织：
 * 1. 软件 I2C：直接驱动 NFC_SCL/NFC_SDA 完成寄存器读写。
 * 2. WS1850 寄存器协议：复位、版本检查、FIFO 收发、IRQ/错误状态解析。
 * 3. 寻卡业务：按配置选择 Type A 或 Type B，周期读取 UID 并维护卡片在线状态。
 */
#include "drv_ws1850.h"
#include "sys_config.h"
#include "bsp_gpio.h"

#include <string.h>

#ifndef FEATURE_QS500_NFC_WS1850
#define FEATURE_QS500_NFC_WS1850        (0U)
#endif

#if FEATURE_QS500_NFC_WS1850
/* 软件 I2C 与芯片复位参数，默认值可由工程配置覆盖。 */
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
/* 发射场强相关参数，实际值与天线匹配、板级调试结果有关。 */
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
/* 同一份驱动支持 Type A 和 Type B，但编译时只选择一种寻卡流程。 */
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

/* 常用 bit mask，寄存器配置和 IRQ/错误位解析时复用。 */
#define WS1850_BIT0                     (0x01U)
#define WS1850_BIT1                     (0x02U)
#define WS1850_BIT2                     (0x04U)
#define WS1850_BIT3                     (0x08U)
#define WS1850_BIT4                     (0x10U)
#define WS1850_BIT5                     (0x20U)
#define WS1850_BIT6                     (0x40U)
#define WS1850_BIT7                     (0x80U)

/* WS1850 7bit 地址左移并带 R/W 位后的软件 I2C 地址。 */
#define WS1850_I2C_ADDR_WRITE           (0x50U)
#define WS1850_I2C_ADDR_READ            (0x51U)

/* WS1850 寄存器地址表，只保留本驱动实际访问到的寄存器。 */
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

/* WS1850 命令码：空闲、收发、软件复位。 */
#define WS1850_CMD_IDLE                 (0x00U)
#define WS1850_CMD_TRANSCEIVE           (0x0CU)
#define WS1850_CMD_RESET_PHASE          (0x0FU)

/* 当前兼容的 WS1850 S/T 版本号。 */
#define WS1850_VERSION_S                (0x15U)
#define WS1850_VERSION_T                (0x18U)

/* CommIrqReg 相关中断位，用于判断收发完成、超时或错误。 */
#define WS1850_IRQ_TXI                  (WS1850_BIT6)
#define WS1850_IRQ_RXI                  (WS1850_BIT5)
#define WS1850_IRQ_IDLE                 (WS1850_BIT4)
#define WS1850_IRQ_ERRI                 (WS1850_BIT1)
#define WS1850_IRQ_TIMER                (WS1850_BIT0)
#define WS1850_IRQ_LOALERT              (WS1850_BIT2)
#define WS1850_IRQ_HIALERT              (WS1850_BIT3)

/* ErrorReg 中需要关注的协议错误位。 */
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

typedef enum {
    WS1850_ERR_NONE = 0,     /* 无错误。 */
    WS1850_ERR_NACK = 1,     /* I2C 地址、寄存器或数据阶段未收到 ACK。 */
    WS1850_ERR_PARAM = 2,    /* 上层传入参数非法。 */
    WS1850_ERR_VERSION = 3,  /* VersionReg 不在兼容范围内。 */
    WS1850_ERR_CONFIG = 4,   /* 复位或协议配置失败。 */
    WS1850_ERR_PROTO = 5     /* 预留：协议层错误。 */
} WS1850_Error_t;

typedef enum {
    WS1850_PROTO_OK = 0,         /* 收发成功。 */
    WS1850_PROTO_ERR = 2,        /* 寄存器访问或协议流程异常。 */
    WS1850_PROTO_NOTAG = 3,      /* 定时器超时，认为当前无卡。 */
    WS1850_PROTO_COLL = 4,       /* 场内多卡或碰撞。 */
    WS1850_PROTO_INTEGRITY = 5,  /* CRC、奇偶或协议校验失败。 */
    WS1850_PROTO_OVERFLOW = 6    /* 接收 FIFO 数据超过调用方缓存。 */
} WS1850_ProtoStatus_t;

/* 驱动运行状态，供上层判断 NFC 芯片是否在线。 */
WS1850_Status_t g_ws1850_status = {0};
/* 最近一次寻卡结果，供 app_nfc 读取并转换为白名单业务事件。 */
WS1850_CardInfo_t g_ws1850_card_info = {0};
/* 系统毫秒节拍，由 TIM1 中断维护，NFC 任务用它做周期调度。 */
extern volatile uint32_t sys_tick_1ms;

#if FEATURE_QS500_NFC_WS1850
/* 分别记录链路健康检查和寻卡轮询的上一次执行时间。 */
static uint32_t s_last_link_poll_ms = 0U;
static uint32_t s_last_card_poll_ms = 0U;
#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_B)
/* Type B 的 Frame Waiting Integer，会根据 ATQB 响应动态更新。 */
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
    /* 空闲时 SDA/SCL 为高，SCL 高电平期间 SDA 拉低产生 START。 */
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
    /* SCL 高电平期间 SDA 由低变高产生 STOP，释放总线。 */
    WS1850_SDA_Low();
    WS1850_I2C_Delay();
    WS1850_SCL_High();
    WS1850_I2C_Delay();
    WS1850_SDA_High();
    WS1850_I2C_Delay();
}

static bool WS1850_I2C_WriteByte(uint8_t tx_data)
{
    /* MSB first 输出 8bit，SCL 高电平期间从设备采样 SDA。 */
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

    /* 第 9 个时钟释放 SDA 读取 ACK，SDA 为低表示从设备应答。 */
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

    /* 释放 SDA 后逐 bit 采样，仍按 MSB first 组合接收字节。 */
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

    /* 多字节读取时发送 ACK 继续读；最后一字节发送 NACK 结束。 */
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

/**
 * @brief 判断 VersionReg 是否为当前驱动认可的 WS1850 型号。
 */
static bool WS1850_IsVersionOk(uint8_t version)
{
    return (version == WS1850_VERSION_S) || (version == WS1850_VERSION_T);
}

/**
 * @brief 读改写置位寄存器中的指定 bit。
 */
static bool WS1850_SetBitMask(uint8_t reg_addr, uint8_t mask)
{
    uint8_t reg_val = 0U;
    if (!Drv_WS1850_ReadReg(reg_addr, &reg_val)) return false;
    reg_val |= mask;
    return Drv_WS1850_WriteReg(reg_addr, reg_val);
}

/**
 * @brief 读改写清除寄存器中的指定 bit。
 */
static bool WS1850_ClearBitMask(uint8_t reg_addr, uint8_t mask)
{
    uint8_t reg_val = 0U;
    if (!Drv_WS1850_ReadReg(reg_addr, &reg_val)) return false;
    reg_val = (uint8_t)(reg_val & (uint8_t)(~mask));
    return Drv_WS1850_WriteReg(reg_addr, reg_val);
}

/**
 * @brief 配置 WS1850 内部定时器超时时间。
 *
 * Type B 会从 ATQB 中解析 FWI 并重新设置等待时间；Type A 初始化时使用固定值。
 */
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

/**
 * @brief 清空当前卡片缓存，让上层看到稳定的“无卡”状态。
 */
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

/**
 * @brief 打开 RF 发射场。
 */
static bool WS1850_AntennaOn(void)
{
    uint8_t val = 0U;
    if (!Drv_WS1850_ReadReg(WS1850_REG_TX_CONTROL, &val)) return false;
    val |= 0x03U;
    return Drv_WS1850_WriteReg(WS1850_REG_TX_CONTROL, val);
}

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_A)
/**
 * @brief 配置 WS1850 为 ISO14443 Type A 寻卡参数。
 */
static bool WS1850_ConfigTypeA(void)
{
    /* 清 Crypto1 和中断使能高位，再写入调制、接收和天线场强参数。 */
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
/**
 * @brief 配置 WS1850 为 ISO14443 Type B 寻卡参数。
 */
static bool WS1850_ConfigTypeB(void)
{
    /* Type B 需要额外配置 TypeBReg、ModGsPReg 以及 TX/RX 模式位。 */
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

/**
 * @brief 硬件复位 + 软件复位 + 版本检查 + 协议参数配置。
 *
 * 该函数是初始化和离线恢复的公共入口，成功后会清空旧卡信息，
 * 避免上层继续使用复位前残留的 UID。
 */
static bool WS1850_ResetAndConfigure(void)
{
    uint8_t val = 0U;

    /* RST 低脉冲复位芯片，再等待内部时钟和寄存器恢复可访问。 */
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

    /* 根据编译配置只初始化一种卡协议，减少运行时分支和误配置风险。 */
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
/**
 * @brief 计算 ISO14443 Type A 使用的 CRC_A。
 *
 * SELECT 命令需要在发送 UID+BCC 后追加 CRC_A，本函数只服务 Type A 流程。
 */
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

/**
 * @brief 通过 WS1850 FIFO 执行一次收发事务。
 * @param tx_buf       发送数据缓存。
 * @param tx_len       发送字节数。
 * @param tx_last_bits 最后一个发送字节实际有效 bit 数，0 表示整字节发送。
 * @param rx_buf       接收缓存。
 * @param rx_len       输入为接收缓存容量，输出为实际接收字节数。
 * @param rx_bits      输出实际接收 bit 数，允许传 NULL。
 * @return 协议层状态，用于区分成功、无卡、碰撞、校验错误和缓存溢出。
 */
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

    /* 进入空闲、打开需要关注的 IRQ、清历史 IRQ、清 FIFO。 */
    if (!Drv_WS1850_WriteReg(WS1850_REG_COMMAND, WS1850_CMD_IDLE)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_COMIEN, (uint8_t)(WS1850_BIT7 | WS1850_IRQ_TXI | WS1850_IRQ_RXI | WS1850_IRQ_IDLE | WS1850_IRQ_TIMER | WS1850_IRQ_LOALERT | WS1850_IRQ_HIALERT | WS1850_IRQ_ERRI))) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_COMIRQ, 0x7FU)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_DIVIRQ, 0x7FU)) return WS1850_PROTO_ERR;
    if (!WS1850_SetBitMask(WS1850_REG_FIFO_LEVEL, WS1850_BIT7)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, bit_framing)) return WS1850_PROTO_ERR;

    /* 先把完整命令帧写入 FIFO，再启动 Transceive 并置 StartSend。 */
    for (uint8_t i = 0U; i < tx_len; i++) {
        if (!Drv_WS1850_WriteReg(WS1850_REG_FIFO_DATA, tx_buf[i])) return WS1850_PROTO_ERR;
    }

    if (!Drv_WS1850_WriteReg(WS1850_REG_COMMAND, WS1850_CMD_TRANSCEIVE)) return WS1850_PROTO_ERR;
    if (!Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, (uint8_t)(bit_framing | WS1850_BIT7))) return WS1850_PROTO_ERR;

    /* 轮询 IRQ 等待接收完成、空闲、定时器超时或错误中断。 */
    for (uint16_t wait = 0U; wait < 3000U; wait++) {
        if (!Drv_WS1850_ReadReg(WS1850_REG_COMIRQ, &irq)) return WS1850_PROTO_ERR;
        if ((irq & (WS1850_IRQ_RXI | WS1850_IRQ_IDLE | WS1850_IRQ_TIMER | WS1850_IRQ_ERRI)) != 0U) {
            irq_hit = true;
            break;
        }
        std_delayus(20U);
    }

    /* 清 StartSend，避免后续事务复用旧的发送触发位。 */
    (void)Drv_WS1850_WriteReg(WS1850_REG_BIT_FRAMING, bit_framing);

    if (!irq_hit) {
        return WS1850_PROTO_ERR;
    }

    if ((irq & WS1850_IRQ_TIMER) != 0U) {
        return WS1850_PROTO_NOTAG;
    }

    /* 从 ErrorReg 转换为上层可识别的协议状态。 */
    if (!Drv_WS1850_ReadReg(WS1850_REG_ERROR, &err)) return WS1850_PROTO_ERR;
    if ((err & WS1850_ERR_COLL) != 0U) return WS1850_PROTO_COLL;
    if ((err & (WS1850_ERR_CRC | WS1850_ERR_PARITY | WS1850_ERR_PROTOCOL)) != 0U) {
        return WS1850_PROTO_INTEGRITY;
    }

    if (!Drv_WS1850_ReadReg(WS1850_REG_FIFO_LEVEL, &fifo_len)) return WS1850_PROTO_ERR;
    if (fifo_len > *rx_len) {
        return WS1850_PROTO_OVERFLOW;
    }

    /* 将 FIFO 数据读出到调用方缓存。 */
    for (uint8_t i = 0U; i < fifo_len; i++) {
        if (!Drv_WS1850_ReadReg(WS1850_REG_FIFO_DATA, &rx_buf[i])) return WS1850_PROTO_ERR;
    }

    *rx_len = fifo_len;
    if (rx_bits != NULL) {
        if (!Drv_WS1850_ReadReg(WS1850_REG_CONTROL, &ctrl)) return WS1850_PROTO_ERR;
        {
            /* ControlReg[2:0] 记录最后一个接收字节的有效 bit 数。 */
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

/**
 * @brief 整字节收发封装，常规 Type A/Type B 命令都走该入口。
 */
static WS1850_ProtoStatus_t WS1850_Transceive(const uint8_t *tx_buf,
                                              uint8_t tx_len,
                                              uint8_t *rx_buf,
                                              uint8_t *rx_len,
                                              uint16_t *rx_bits)
{
    return WS1850_TransceiveEx(tx_buf, tx_len, 0U, rx_buf, rx_len, rx_bits);
}

#if (WS1850_PROTOCOL_SELECT == WS1850_PROTOCOL_TYPE_A)
/**
 * @brief Type A REQA/WUPA 寻卡请求。
 *
 * REQALL 只发送 7bit，所以这里调用 TransceiveEx 并设置 tx_last_bits=7。
 */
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
    /* Type A ATQA 固定 16bit，长度不对说明场内响应异常。 */
    if ((rx_bits != 16U) || (rx_len < 2U)) return WS1850_PROTO_ERR;
    atqa[0] = rx_buf[0];
    atqa[1] = rx_buf[1];
    return WS1850_PROTO_OK;
}

/**
 * @brief Type A 一级防冲突，读取 4 字节 UID 和 BCC。
 */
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

    /* BCC 为 UID 四字节异或，用于排除防冲突阶段的数据损坏。 */
    bcc_calc = (uint8_t)(rx_buf[0] ^ rx_buf[1] ^ rx_buf[2] ^ rx_buf[3]);
    if (bcc_calc != rx_buf[4]) return WS1850_PROTO_INTEGRITY;

    uid_out[0] = rx_buf[0];
    uid_out[1] = rx_buf[1];
    uid_out[2] = rx_buf[2];
    uid_out[3] = rx_buf[3];
    *bcc_out = rx_buf[4];
    return WS1850_PROTO_OK;
}

/**
 * @brief Type A SELECT，确认防冲突读到的 UID。
 */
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
    /* SELECT 帧需要附加 CRC_A，由主控侧计算后写入 FIFO。 */
    WS1850_CalcCrcA(tx, 7U, &tx[7], &tx[8]);

    st = WS1850_Transceive(tx, 9U, rx, &rx_len, &rx_bits);
    if (st != WS1850_PROTO_OK) return st;
    if (rx_bits < 8U) return WS1850_PROTO_ERR;
    return WS1850_PROTO_OK;
}

/**
 * @brief 完成一次 Type A 寻卡读 UID 流程。
 *
 * 业务顺序为 RequestA -> AnticollA -> SelectA，任一步失败都会把错误状态返回给轮询任务。
 */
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
/**
 * @brief Type B REQB/WUPB 请求，读取 ATQB。
 */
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
    /* ATQB 至少 12 字节/96bit，太短一般说明协议响应不完整。 */
    if ((st == WS1850_PROTO_OK) && (rx_bits < 96U)) return WS1850_PROTO_ERR;
    if ((st == WS1850_PROTO_OK) && (*atqb_len > 11U)) {
        /* ATQB[11] 高 4bit 是 FWI，后续 ATTRIB/读卡号需按它调整等待时间。 */
        s_fwi = (uint8_t)((atqb[11] >> 4U) & 0x0FU);
        (void)WS1850_SetTmo(s_fwi);
    }
    return st;
}

/**
 * @brief Type B ATTRIB，选择刚刚返回 ATQB 的卡片。
 */
static WS1850_ProtoStatus_t WS1850_AttribB(const uint8_t *atqb, uint8_t atqb_len)
{
    uint8_t frame[9];
    uint8_t ans_len = 4U;
    uint16_t rx_bits = 0U;

    if ((atqb == NULL) || (atqb_len < 5U)) return WS1850_PROTO_ERR;
    if (!WS1850_SetTmo(s_fwi)) return WS1850_PROTO_ERR;
    if (!WS1850_SetBitMask(WS1850_REG_TYPEB, (uint8_t)(WS1850_BIT7 | WS1850_BIT6))) return WS1850_PROTO_ERR;

    /* ATTRIB 帧携带 ATQB 中的 PUPI，用来指定要激活的那张 Type B 卡。 */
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

/**
 * @brief Type B 卡号读取命令。
 *
 * 这里使用项目当前设备约定的 APDU/私有命令格式，成功后至少返回 8 字节卡号。
 */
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

/**
 * @brief 完成一次 Type B 寻卡读卡号流程。
 *
 * 业务顺序为 RequestB -> AttribB -> GetIdCardNum，同时保留 ATQB 供调试或上层诊断。
 */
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
/**
 * @brief 将一次成功寻卡结果写入全局卡片状态。
 */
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

    /* Type B 保留 ATQB；Type A 没有 ATQB，需要清空旧缓存避免误读。 */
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

/**
 * @brief 执行一次寻卡轮询，并根据结果维护卡片存在状态。
 *
 * 成功时立即刷新 UID/协议/last_seen_ms；失败时只更新协议状态。
 * 如果此前已有卡片，但连续超过 WS1850_CARD_LOST_TIMEOUT_MS 未再次读到，
 * 才把 present 清零，避免偶发一次超时导致 UI 或开锁逻辑抖动。
 */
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
    /* 当前编译为 Type A：只读 4 字节 UID，后续由应用层做白名单匹配。 */
    st = WS1850_ReadTypeA(uid_tmp, &uid_len);
    if (st == WS1850_PROTO_OK) {
        WS1850_SetCardDetected(now_ms, WS1850_PROTO_TYPEA, uid_tmp, uid_len, NULL, 0U, st);
        return;
    }
#else
    uid_len = 10U;
    atqb_len = 16U;
    /* 当前编译为 Type B：保存 ATQB，并读取项目约定的 8 字节卡号。 */
    st = WS1850_ReadTypeB(uid_tmp, &uid_len, atqb_tmp, &atqb_len);
    if (st == WS1850_PROTO_OK) {
        WS1850_SetCardDetected(now_ms, WS1850_PROTO_TYPEB, uid_tmp, uid_len, atqb_tmp, atqb_len, st);
        return;
    }
#endif

    g_ws1850_card_info.last_proto_status = (uint8_t)st;

    /* 离场判定采用超时清除，给射频瞬时读卡失败留恢复窗口。 */
    if (g_ws1850_card_info.present && ((now_ms - g_ws1850_card_info.last_seen_ms) > WS1850_CARD_LOST_TIMEOUT_MS)) {
        g_ws1850_card_info.present = false;
        g_ws1850_card_info.protocol = WS1850_PROTO_NONE;
        g_ws1850_card_info.uid_len = 0U;
        g_ws1850_card_info.atqb_len = 0U;
    }
}
#endif

/**
 * @brief 写 WS1850 寄存器。
 *
 * 软件 I2C 写事务顺序为 START -> 写地址 -> 寄存器地址 -> 数据 -> STOP。
 * 任一阶段 NACK 都会统计错误并记录 WS1850_ERR_NACK。
 */
bool Drv_WS1850_WriteReg(uint8_t reg_addr, uint8_t reg_val)
{
#if FEATURE_QS500_NFC_WS1850
    WS1850_I2C_Start();
    if (!WS1850_I2C_WriteByte(WS1850_I2C_ADDR_WRITE)) goto write_fail;
    if (!WS1850_I2C_WriteByte(reg_addr)) goto write_fail;
    if (!WS1850_I2C_WriteByte(reg_val)) goto write_fail;
    WS1850_I2C_Stop();
    /* ok_count/err_count 只统计 I2C 事务健康度，不代表寻卡协议是否成功。 */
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

/**
 * @brief 读 WS1850 寄存器。
 *
 * 软件 I2C 读事务顺序为 START -> 写地址 -> 寄存器地址 -> repeated START -> 读地址 -> 数据 -> STOP。
 */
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

    /* 重复起始后切换到读方向，读取单字节寄存器并发送 NACK 结束。 */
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

/**
 * @brief 初始化 WS1850 驱动状态和硬件。
 */
void Drv_WS1850_Init(void)
{
#if FEATURE_QS500_NFC_WS1850
    /* 先清运行状态，确保即便后续初始化失败，上层也不会看到旧在线状态。 */
    g_ws1850_status.initialized = false;
    g_ws1850_status.online = false;
    g_ws1850_status.version = 0U;
    g_ws1850_status.last_error = 0U;
    g_ws1850_status.ok_count = 0U;
    g_ws1850_status.err_count = 0U;
    WS1850_ResetCardInfo();

    /* 复位和配置成功后才启动链路检查/寻卡两个周期任务的时间基准。 */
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
    /* NFC 功能关闭时仍清空对外状态，避免应用层读取到未初始化数据。 */
    memset(&g_ws1850_card_info, 0, sizeof(g_ws1850_card_info));
    g_ws1850_card_info.protocol = WS1850_PROTO_NONE;
    g_ws1850_card_info.last_proto_status = (uint8_t)WS1850_PROTO_NOTAG;
#endif
}

/**
 * @brief WS1850 驱动主任务。
 *
 * 该任务由主循环周期调用，内部用 sys_tick_1ms 做软定时：
 * 1. 每 WS1850_POLL_INTERVAL_MS 读取 VersionReg，确认芯片链路在线。
 * 2. 如果版本读取失败，则清卡片状态并尝试复位重配，恢复后继续寻卡。
 * 3. 链路在线时，每 WS1850_CARD_POLL_INTERVAL_MS 执行一次寻卡。
 */
void Drv_WS1850_Task(void)
{
#if FEATURE_QS500_NFC_WS1850
    uint32_t now_ms = sys_tick_1ms;
    uint8_t version = 0U;

    /* 低频链路健康检查：VersionReg 读通且版本合法，才认为芯片在线。 */
    if ((now_ms - s_last_link_poll_ms) >= WS1850_POLL_INTERVAL_MS) {
        s_last_link_poll_ms = now_ms;

        if (Drv_WS1850_ReadReg(WS1850_REG_VERSION, &version) && WS1850_IsVersionOk(version)) {
            g_ws1850_status.version = version;
            g_ws1850_status.online = true;
            if (!g_ws1850_status.initialized) {
                /* 曾经掉线后又能读到版本号时，重新配置寄存器和天线。 */
                if (WS1850_ResetAndConfigure()) {
                    g_ws1850_status.initialized = true;
                    g_ws1850_status.online = true;
                }
            }
            WS1850_SetError(WS1850_ERR_NONE);
        } else {
            /* 通信失败时立即清除在线/初始化标志和卡片缓存，再尝试恢复芯片。 */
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

    /* 芯片还没恢复前，上层只能看到无卡，避免用离线前的 UID 继续触发业务。 */
    if (!g_ws1850_status.initialized || !g_ws1850_status.online) {
        g_ws1850_card_info.present = false;
        return;
    }

    /* 高频寻卡：只在链路在线时执行，寻卡结果由 WS1850_CardPollStep 维护。 */
    if ((now_ms - s_last_card_poll_ms) >= WS1850_CARD_POLL_INTERVAL_MS) {
        s_last_card_poll_ms = now_ms;
        WS1850_CardPollStep(now_ms);
    }
#endif
}
