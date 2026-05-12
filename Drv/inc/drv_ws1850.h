#ifndef __DRV_WS1850_H
#define __DRV_WS1850_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @file drv_ws1850.h
 * @brief WS1850 NFC 读卡芯片驱动对外接口。
 *
 * 该头文件只暴露应用层需要关注的设备在线状态、当前卡片信息以及寄存器读写接口。
 * 具体的软件 I2C 时序、WS1850 初始化配置、Type A/Type B 寻卡流程都封装在源文件内。
 */

typedef struct {
    bool initialized;      /* 驱动是否已经完成复位、版本检查和协议参数配置。 */
    bool online;           /* WS1850 芯片当前是否能正常响应寄存器访问。 */
    uint8_t version;       /* 最近一次读取到的 WS1850 VersionReg 值。 */
    uint8_t last_error;    /* 最近一次驱动层错误码，便于上层诊断离线或配置失败原因。 */
    uint32_t ok_count;     /* I2C 寄存器访问成功计数，用于粗略观察通信健康度。 */
    uint32_t err_count;    /* I2C 寄存器访问失败计数，用于判断线路或芯片异常。 */
} WS1850_Status_t;

typedef struct {
    bool present;             /* 当前轮询窗口内是否认为卡片仍在场。 */
    uint8_t protocol;         /* 0=none, 1=TypeA, 2=TypeB。 */
    uint8_t atqb[16];         /* Type B 卡返回的 ATQB 数据缓存，Type A 时保持为空。 */
    uint8_t atqb_len;         /* atqb[] 中有效字节数。 */
    uint8_t uid[10];          /* 读取到的卡号/UID 缓存，长度由 uid_len 指示。 */
    uint8_t uid_len;          /* uid[] 中有效字节数。 */
    uint8_t last_proto_status; /* 最近一次寻卡协议状态，区分无卡、碰撞、校验失败等情况。 */
    uint32_t last_seen_ms;    /* 最近一次成功读到卡片的系统毫秒时间戳。 */
} WS1850_CardInfo_t;

/* 卡片协议类型，供 g_ws1850_card_info.protocol 使用。 */
#define WS1850_PROTO_NONE             (0U)
#define WS1850_PROTO_TYPEA            (1U)
#define WS1850_PROTO_TYPEB            (2U)

extern WS1850_Status_t g_ws1850_status;
extern WS1850_CardInfo_t g_ws1850_card_info;

/**
 * @brief 初始化 WS1850 驱动。
 *
 * 开启 NFC 功能时会复位芯片、检查版本号、配置所选协议参数并打开天线；
 * 未开启功能时只清空卡片缓存，保证上层读取到稳定的“无卡”状态。
 */
void Drv_WS1850_Init(void);

/**
 * @brief WS1850 周期任务。
 *
 * 由主循环定期调用，内部按毫秒节拍分两类工作：
 * 1. 低频检查芯片版本号，发现离线时尝试复位重配。
 * 2. 较高频执行寻卡流程，并维护卡片存在/丢失状态。
 */
void Drv_WS1850_Task(void);

/**
 * @brief 读取 WS1850 单个寄存器。
 * @param reg_addr 寄存器地址。
 * @param reg_val  读取结果输出指针。
 * @return true 表示 I2C 访问成功，false 表示参数错误或芯片未应答。
 */
bool Drv_WS1850_ReadReg(uint8_t reg_addr, uint8_t *reg_val);

/**
 * @brief 写入 WS1850 单个寄存器。
 * @param reg_addr 寄存器地址。
 * @param reg_val  要写入的寄存器值。
 * @return true 表示 I2C 访问成功，false 表示芯片未应答或 NFC 功能未启用。
 */
bool Drv_WS1850_WriteReg(uint8_t reg_addr, uint8_t reg_val);

#endif
