/**
 * @file app_nfc.h
 * @brief 应用层 NFC 业务接口。
 * @note 封装卡片白名单、学习模式、匹配事件和业务状态查询。
 */
#ifndef __APP_NFC_H
#define __APP_NFC_H

#include <stdbool.h>
#include <stdint.h>

#include "sys_config.h"

/** NFC UID 最大缓存长度，兼容常见 4/7/10 字节 UID。 */
#define APP_NFC_UID_MAX_LEN            (10U)

/** NFC 白名单最大卡槽数量。 */
#define APP_NFC_WHITELIST_SLOT_MAX     (5U)

/**
 * @brief NFC 白名单卡槽。
 */
typedef struct {
    bool valid;                         /* 当前卡槽是否有效 */
    uint8_t protocol;                   /* 卡片协议类型，由底层 NFC 驱动解析得到 */
    uint8_t uid_len;                    /* UID 实际长度 */
    uint8_t uid[APP_NFC_UID_MAX_LEN];   /* UID 数据缓存 */
} App_NFC_WhitelistSlot_t;

/**
 * @brief NFC 鉴权状态。
 */
typedef enum {
    APP_NFC_AUTH_IDLE = 0,       /* 未发生鉴权结果 */
    APP_NFC_AUTH_MATCH = 1,      /* 卡片匹配白名单 */
    APP_NFC_AUTH_UNMATCH = 2     /* 卡片未匹配白名单 */
} App_NFC_AuthState_t;

/**
 * @brief NFC 业务事件。
 */
typedef enum {
    APP_NFC_EVENT_NONE = 0,      /* 无新事件 */
    APP_NFC_EVENT_MATCH = 1,     /* 产生匹配事件 */
    APP_NFC_EVENT_UNMATCH = 2    /* 产生未匹配事件 */
} App_NFC_Event_t;

/**
 * @brief NFC 业务运行状态。
 */
typedef struct {
    bool learn_mode;                    /* 是否处于学习卡模式 */
    uint32_t learn_deadline_ms;         /* 学习模式超时时间点，单位 ms */
    uint8_t slot_count;                 /* 当前有效白名单卡数量 */
    uint8_t next_overwrite_slot;        /* 白名单满时下一次覆盖的卡槽序号 */
    App_NFC_AuthState_t auth_state;     /* 最近一次鉴权状态 */
    bool match_cmd_active;              /* 匹配提示命令是否处于激活状态 */
    bool unmatch_cmd_active;            /* 未匹配提示命令是否处于激活状态 */
} App_NFC_BizStatus_t;

/**
 * @brief NFC 业务状态全局对象。
 */
extern App_NFC_BizStatus_t g_app_nfc_biz_status;

/**
 * @brief 初始化 NFC 业务模块。
 */
void App_NFC_Init(void);

/**
 * @brief NFC 业务周期任务。
 *
 * 该任务消费 WS1850 驱动层输出的卡片信息，完成白名单学习、匹配/未匹配防抖、
 * 一次性事件输出和提示命令脉冲超时维护。
 */
void App_NFC_Task(void);

/**
 * @brief 进入 NFC 学习卡模式。
 */
void App_NFC_EnterLearnMode(void);

/**
 * @brief 退出 NFC 学习卡模式。
 */
void App_NFC_ExitLearnMode(void);

/**
 * @brief 清空 NFC 白名单。
 */
void App_NFC_ClearWhitelist(void);

/**
 * @brief 查询最近一次 NFC 鉴权是否匹配。
 * @retval true 最近一次鉴权匹配。
 * @retval false 最近一次鉴权未匹配或无鉴权结果。
 */
bool App_NFC_IsCardMatched(void);

/**
 * @brief 查询最近一次 NFC 鉴权是否未匹配。
 * @retval true 最近一次鉴权未匹配。
 * @retval false 最近一次鉴权匹配或无鉴权结果。
 */
bool App_NFC_IsCardUnmatched(void);

/**
 * @brief 弹出一个 NFC 业务事件。
 * @retval App_NFC_Event_t 当前待处理事件，读取后事件会被消费。
 */
App_NFC_Event_t App_NFC_PopEvent(void);

/**
 * @brief 获取当前 NFC 白名单有效卡数量。
 * @retval uint8_t 有效白名单卡数量。
 */
uint8_t App_NFC_GetWhitelistCount(void);

/**
 * @brief 获取 NFC 白名单卡槽数组。
 * @retval const App_NFC_WhitelistSlot_t* 白名单卡槽数组首地址。
 */
const App_NFC_WhitelistSlot_t *App_NFC_GetWhitelistSlots(void);

#endif
