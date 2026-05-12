/**
 * @file app_nfc.c
 * @brief 应用层 NFC 业务逻辑。
 * @note 负责 WS1850 卡片识别结果的白名单匹配、学习卡、事件生成以及白名单 Flash 持久化。
 */
#include "app_nfc.h"
#include "drv_ws1850.h"
#include "bsp_flash.h"

#include <stddef.h>
#include <string.h>

/* 系统 1ms Tick，由 BSP 定时器维护，用于学习模式超时和提示命令脉宽计时。 */
extern volatile uint32_t sys_tick_1ms;

#if FEATURE_QS500_NFC_WS1850
#ifndef WS1850_LEARN_MODE_TIMEOUT_MS
/* 学习卡模式默认超时时间，单位 ms。 */
#define WS1850_LEARN_MODE_TIMEOUT_MS    (30000U)
#endif
#ifndef WS1850_MATCH_DEBOUNCE_COUNT
/* 匹配状态连续确认次数，避免单次读卡抖动直接触发业务事件。 */
#define WS1850_MATCH_DEBOUNCE_COUNT     (3U)
#endif
#ifndef WS1850_UNMATCH_DEBOUNCE_COUNT
/* 未匹配状态连续确认次数，避免异常读卡瞬态误报。 */
#define WS1850_UNMATCH_DEBOUNCE_COUNT   (3U)
#endif
#ifndef WS1850_CMD_PULSE_MS
/* 匹配/未匹配提示命令保持时间，单位 ms。 */
#define WS1850_CMD_PULSE_MS             (300U)
#endif

/* Flash 存储格式：8 字节头部 + 多个 16 字节卡槽 + 2 字节 CRC16。 */
#define APP_NFC_STORE_MAGIC              (0x3143464EU) /* "NFC1" */
#define APP_NFC_STORE_VERSION            (0x01U)
#define APP_NFC_STORE_SLOT_SIZE          (16U)
#define APP_NFC_STORE_HEADER_SIZE        (8U)
#define APP_NFC_STORE_SLOT_OFFSET(idx)   (APP_NFC_STORE_HEADER_SIZE + ((idx) * APP_NFC_STORE_SLOT_SIZE))
#define APP_NFC_STORE_CRC_OFFSET         (APP_NFC_STORE_SLOT_OFFSET(APP_NFC_WHITELIST_SLOT_MAX))
#define APP_NFC_STORE_TOTAL_SIZE         (APP_NFC_STORE_CRC_OFFSET + 2U)

/* NFC 业务状态全局对象，供应用工作状态机和 UI 查询。 */
App_NFC_BizStatus_t g_app_nfc_biz_status = {0};

/* NFC 白名单运行缓存，启动时从 Flash 读取，学习新卡后写回 Flash。 */
static App_NFC_WhitelistSlot_t s_nfc_whitelist[APP_NFC_WHITELIST_SLOT_MAX] = {0};

/* 白名单序列化缓冲区，大小与 Flash 中的存储结构保持一致。 */
static uint8_t s_nfc_store_buf[APP_NFC_STORE_TOTAL_SIZE] = {0};

/* 防抖候选状态：只有连续多次读到相同状态后才更新正式鉴权状态。 */
static App_NFC_AuthState_t s_nfc_candidate_state = APP_NFC_AUTH_IDLE;

/* 待消费的 NFC 业务事件，由 App_NFC_PopEvent() 读取并清除。 */
static App_NFC_Event_t s_nfc_pending_event = APP_NFC_EVENT_NONE;

/* 候选状态连续出现次数，用于匹配/未匹配防抖。 */
static uint8_t s_nfc_candidate_count = 0U;

/* 匹配提示命令的截止时间点，超过后自动清除 match_cmd_active。 */
static uint32_t s_nfc_match_cmd_until_ms = 0U;

/* 未匹配提示命令的截止时间点，超过后自动清除 unmatch_cmd_active。 */
static uint32_t s_nfc_unmatch_cmd_until_ms = 0U;

/**
 * @brief 判断指定截止时间是否已经到达。
 * @param now_ms 当前系统时间，单位 ms。
 * @param deadline_ms 截止时间点，单位 ms。
 * @retval true 已到达或超过截止时间。
 * @retval false 尚未到达截止时间。
 * @note 使用有符号差值比较，可兼容 32 位 Tick 回绕。
 */
static bool App_NFC_TimeExpired(uint32_t now_ms, uint32_t deadline_ms)
{
    return ((int32_t)(now_ms - deadline_ms) >= 0);
}

/**
 * @brief 计算 NFC 白名单存储数据的 CRC16。
 * @param data 待计算数据首地址。
 * @param len 数据长度。
 * @retval uint16_t CRC16 校验值。
 * @note 当前实现使用 0xA001 多项式，初始值为 0xFFFF。
 */
static uint16_t App_NFC_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;

    for (uint16_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            if ((crc & 0x0001U) != 0U) {
                crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
            } else {
                crc >>= 1U;
            }
        }
    }

    return crc;
}

/**
 * @brief 比较两组 UID 是否一致。
 * @param a_uid 第一组 UID 数据。
 * @param a_len 第一组 UID 长度。
 * @param b_uid 第二组 UID 数据。
 * @param b_len 第二组 UID 长度。
 * @retval true UID 长度和内容均一致。
 * @retval false UID 无效或内容不一致。
 */
static bool App_NFC_UidEqual(const uint8_t *a_uid, uint8_t a_len, const uint8_t *b_uid, uint8_t b_len)
{
    if ((a_uid == NULL) || (b_uid == NULL)) return false;
    if (a_len != b_len) return false;
    if (a_len == 0U) return false;
    if (a_len > APP_NFC_UID_MAX_LEN) return false;
    return (memcmp(a_uid, b_uid, a_len) == 0);
}

/**
 * @brief 清空运行期白名单卡槽。
 * @note 仅清空 RAM 中的白名单缓存和计数，不直接擦写 Flash。
 */
static void App_NFC_ClearWhitelistSlots(void)
{
    memset(s_nfc_whitelist, 0, sizeof(s_nfc_whitelist));
    g_app_nfc_biz_status.slot_count = 0U;
    g_app_nfc_biz_status.next_overwrite_slot = 0U;
}

/**
 * @brief 重新统计有效白名单卡槽数量。
 * @note 同时修正 next_overwrite_slot，防止存储数据异常导致越界。
 */
static void App_NFC_RecountSlots(void)
{
    uint8_t cnt = 0U;

    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        if (s_nfc_whitelist[i].valid) {
            cnt++;
        }
    }

    g_app_nfc_biz_status.slot_count = cnt;
    if (g_app_nfc_biz_status.next_overwrite_slot >= APP_NFC_WHITELIST_SLOT_MAX) {
        g_app_nfc_biz_status.next_overwrite_slot = 0U;
    }
}

/**
 * @brief 按 UID 和协议类型查找白名单卡槽。
 * @param uid 待查找 UID。
 * @param uid_len UID 长度。
 * @param protocol 卡片协议类型。
 * @retval >=0 匹配到的卡槽下标。
 * @retval -1 未找到匹配卡槽。
 */
static int8_t App_NFC_FindSlotByUid(const uint8_t *uid, uint8_t uid_len, uint8_t protocol)
{
    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        if (!s_nfc_whitelist[i].valid) continue;
        if (s_nfc_whitelist[i].protocol != protocol) continue;
        if (App_NFC_UidEqual(s_nfc_whitelist[i].uid,
                             s_nfc_whitelist[i].uid_len,
                             uid,
                             uid_len)) {
            return (int8_t)i;
        }
    }

    return -1;
}

/**
 * @brief 查找第一个空白白名单卡槽。
 * @retval >=0 空卡槽下标。
 * @retval -1 当前白名单已满。
 */
static int8_t App_NFC_FindEmptySlot(void)
{
    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        if (!s_nfc_whitelist[i].valid) {
            return (int8_t)i;
        }
    }

    return -1;
}

/**
 * @brief 将白名单运行状态序列化为 Flash 存储格式。
 * @param buf 输出缓冲区，长度必须不小于 APP_NFC_STORE_TOTAL_SIZE。
 */
static void App_NFC_SerializeStore(uint8_t *buf)
{
    uint8_t offset = 0U;

    /* 先清零整块存储镜像，保证保留字节和未使用 UID 字节有确定值。 */
    memset(buf, 0, APP_NFC_STORE_TOTAL_SIZE);

    /* 存储头：Magic、版本、有效卡数、下一个覆盖卡槽和保留字节。 */
    buf[offset++] = (uint8_t)(APP_NFC_STORE_MAGIC & 0xFFU);
    buf[offset++] = (uint8_t)((APP_NFC_STORE_MAGIC >> 8U) & 0xFFU);
    buf[offset++] = (uint8_t)((APP_NFC_STORE_MAGIC >> 16U) & 0xFFU);
    buf[offset++] = (uint8_t)((APP_NFC_STORE_MAGIC >> 24U) & 0xFFU);
    buf[offset++] = (uint8_t)APP_NFC_STORE_VERSION;
    buf[offset++] = g_app_nfc_biz_status.slot_count;
    buf[offset++] = g_app_nfc_biz_status.next_overwrite_slot;
    buf[offset++] = 0U;

    /* 每个卡槽固定 16 字节，便于后续扩展并保持 Flash 结构稳定。 */
    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        uint8_t base = (uint8_t)APP_NFC_STORE_SLOT_OFFSET(i);
        buf[base + 0U] = s_nfc_whitelist[i].valid ? 1U : 0U;
        buf[base + 1U] = s_nfc_whitelist[i].protocol;
        buf[base + 2U] = s_nfc_whitelist[i].uid_len;
        memcpy(&buf[base + 4U], s_nfc_whitelist[i].uid, APP_NFC_UID_MAX_LEN);
    }

    /* CRC 覆盖头部和全部卡槽，CRC 字段本身不参与计算。 */
    {
        uint16_t crc = App_NFC_Crc16(buf, APP_NFC_STORE_CRC_OFFSET);
        buf[APP_NFC_STORE_CRC_OFFSET] = (uint8_t)(crc & 0xFFU);
        buf[APP_NFC_STORE_CRC_OFFSET + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    }
}

/**
 * @brief 从 Flash 存储镜像反序列化白名单。
 * @param buf 输入缓冲区，内容为 Flash 中读取出的白名单数据。
 * @retval true 存储格式、版本和 CRC 均有效，白名单已加载到 RAM。
 * @retval false 存储数据无效。
 */
static bool App_NFC_DeserializeStore(const uint8_t *buf)
{
    uint32_t magic = 0U;
    uint16_t crc_calc = App_NFC_Crc16(buf, APP_NFC_STORE_CRC_OFFSET);
    uint16_t crc_file = (uint16_t)buf[APP_NFC_STORE_CRC_OFFSET] |
                        (uint16_t)((uint16_t)buf[APP_NFC_STORE_CRC_OFFSET + 1U] << 8U);

    magic = (uint32_t)buf[0] |
            ((uint32_t)buf[1] << 8U) |
            ((uint32_t)buf[2] << 16U) |
            ((uint32_t)buf[3] << 24U);

    if (magic != APP_NFC_STORE_MAGIC) return false;
    if (buf[4] != APP_NFC_STORE_VERSION) return false;
    if (crc_calc != crc_file) return false;

    /* 只有通过 Magic、版本和 CRC 后才替换运行期白名单。 */
    App_NFC_ClearWhitelistSlots();
    g_app_nfc_biz_status.next_overwrite_slot = buf[6];

    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        uint8_t base = (uint8_t)APP_NFC_STORE_SLOT_OFFSET(i);
        uint8_t uid_len = buf[base + 2U];

        /* 忽略无效卡槽和长度异常的卡槽，避免污染运行期白名单。 */
        if ((buf[base + 0U] == 0U) || (uid_len == 0U) || (uid_len > APP_NFC_UID_MAX_LEN)) {
            continue;
        }
        s_nfc_whitelist[i].valid = true;
        s_nfc_whitelist[i].protocol = buf[base + 1U];
        s_nfc_whitelist[i].uid_len = uid_len;
        memcpy(s_nfc_whitelist[i].uid, &buf[base + 4U], APP_NFC_UID_MAX_LEN);
    }

    App_NFC_RecountSlots();
    return true;
}

/**
 * @brief 从 Flash 读取并加载 NFC 白名单。
 * @retval true Flash 数据有效并成功加载。
 * @retval false 读取失败或数据校验失败，此时 RAM 白名单会被清空。
 */
static bool App_NFC_LoadWhitelistFromFlash(void)
{
    if (BSP_Flash_Read(BSP_FLASH_USER_START_ADDR, s_nfc_store_buf, APP_NFC_STORE_TOTAL_SIZE) != BSP_FLASH_OK) {
        App_NFC_ClearWhitelistSlots();
        return false;
    }

    if (!App_NFC_DeserializeStore(s_nfc_store_buf)) {
        App_NFC_ClearWhitelistSlots();
        return false;
    }

    return true;
}

/**
 * @brief 将当前 NFC 白名单写入 Flash。
 * @retval true 写入成功。
 * @retval false 写入失败。
 */
static bool App_NFC_SaveWhitelistToFlash(void)
{
    App_NFC_RecountSlots();
    App_NFC_SerializeStore(s_nfc_store_buf);
    return (BSP_Flash_WriteBytes(BSP_FLASH_USER_START_ADDR, s_nfc_store_buf, APP_NFC_STORE_TOTAL_SIZE) == BSP_FLASH_OK);
}

/**
 * @brief 将卡片加入白名单，或更新已有白名单卡槽。
 * @param protocol 卡片协议类型。
 * @param uid UID 数据。
 * @param uid_len UID 长度。
 * @retval true 白名单已更新并写入 Flash。
 * @retval false 参数无效或 Flash 写入失败。
 * @note 卡槽已满时使用 next_overwrite_slot 轮转覆盖旧卡。
 */
static bool App_NFC_AddOrUpdateCardToWhitelist(uint8_t protocol, const uint8_t *uid, uint8_t uid_len)
{
    int8_t slot = -1;

    if ((uid == NULL) || (uid_len == 0U) || (uid_len > APP_NFC_UID_MAX_LEN)) {
        return false;
    }

    /* 优先更新已有卡；不存在时优先找空槽；满槽后按轮转策略覆盖。 */
    slot = App_NFC_FindSlotByUid(uid, uid_len, protocol);
    if (slot < 0) {
        slot = App_NFC_FindEmptySlot();
    }
    if (slot < 0) {
        slot = (int8_t)g_app_nfc_biz_status.next_overwrite_slot;
        g_app_nfc_biz_status.next_overwrite_slot =
            (uint8_t)((g_app_nfc_biz_status.next_overwrite_slot + 1U) % APP_NFC_WHITELIST_SLOT_MAX);
    }

    /* 写入 RAM 白名单后立即保存，保证掉电后仍保留学习结果。 */
    s_nfc_whitelist[(uint8_t)slot].valid = true;
    s_nfc_whitelist[(uint8_t)slot].protocol = protocol;
    s_nfc_whitelist[(uint8_t)slot].uid_len = uid_len;
    memset(s_nfc_whitelist[(uint8_t)slot].uid, 0, APP_NFC_UID_MAX_LEN);
    memcpy(s_nfc_whitelist[(uint8_t)slot].uid, uid, uid_len);
    App_NFC_RecountSlots();
    return App_NFC_SaveWhitelistToFlash();
}

/**
 * @brief 根据当前卡片信息计算鉴权状态。
 * @param card WS1850 驱动层输出的当前卡片信息。
 * @retval APP_NFC_AUTH_IDLE 当前无有效卡片。
 * @retval APP_NFC_AUTH_MATCH 卡片在白名单中。
 * @retval APP_NFC_AUTH_UNMATCH 卡片有效但未命中白名单，或卡片数据不支持。
 */
static App_NFC_AuthState_t App_NFC_EvaluateCardMatch(const WS1850_CardInfo_t *card)
{
    if ((card == NULL) || (!card->present)) return APP_NFC_AUTH_IDLE;
    if ((card->uid_len == 0U) || (card->uid_len > APP_NFC_UID_MAX_LEN)) return APP_NFC_AUTH_UNMATCH;
    if ((card->protocol != WS1850_PROTO_TYPEA) && (card->protocol != WS1850_PROTO_TYPEB)) return APP_NFC_AUTH_UNMATCH;

    if (App_NFC_FindSlotByUid(card->uid, card->uid_len, card->protocol) >= 0) {
        return APP_NFC_AUTH_MATCH;
    }
    return APP_NFC_AUTH_UNMATCH;
}

/**
 * @brief 初始化 NFC 业务模块。
 * @note 清空运行状态后尝试从 Flash 恢复白名单。
 */
void App_NFC_Init(void)
{
    memset(&g_app_nfc_biz_status, 0, sizeof(g_app_nfc_biz_status));
    g_app_nfc_biz_status.auth_state = APP_NFC_AUTH_IDLE;
    s_nfc_candidate_state = APP_NFC_AUTH_IDLE;
    s_nfc_pending_event = APP_NFC_EVENT_NONE;
    s_nfc_candidate_count = 0U;
    s_nfc_match_cmd_until_ms = 0U;
    s_nfc_unmatch_cmd_until_ms = 0U;
    (void)App_NFC_LoadWhitelistFromFlash();
}

/**
 * @brief NFC 业务周期任务。
 * @note 由调度器周期调用，处理学习模式、卡片鉴权防抖、事件输出和提示命令超时。
 *
 * 本任务位于 WS1850 驱动和 App_Work 状态机之间：
 * 1. 从 g_ws1850_card_info 读取当前卡片 UID/协议；
 * 2. 学习模式下把第一张有效卡写入白名单 Flash，并自动退出学习模式；
 * 3. 正常模式下把当前卡片与白名单匹配，连续多次相同结果后才确认状态；
 * 4. 状态确认后产生一次性 APP_NFC_EVENT_MATCH/UNMATCH 事件，供 App_Work_Task() 消费；
 * 5. 同时拉起短暂的 match/unmatch 命令脉冲，供外部提示或后续输出逻辑使用；
 * 6. 命令脉冲到期后自动清除，避免提示信号长期保持。
 */
void App_NFC_Task(void)
{
    uint32_t now_ms = sys_tick_1ms;
    App_NFC_AuthState_t current_state = APP_NFC_AUTH_IDLE;
    uint8_t threshold = 1U;

    /* 学习模式超时后自动退出，避免长期停留在可写白名单状态。 */
    if (g_app_nfc_biz_status.learn_mode &&
        App_NFC_TimeExpired(now_ms, g_app_nfc_biz_status.learn_deadline_ms)) {
        g_app_nfc_biz_status.learn_mode = false;
    }

    /* 学习模式下读到有效卡后立即写入白名单，并退出学习模式。 */
    if (g_app_nfc_biz_status.learn_mode && g_ws1850_card_info.present) {
        if ((g_ws1850_card_info.uid_len > 0U) && (g_ws1850_card_info.uid_len <= APP_NFC_UID_MAX_LEN)) {
            (void)App_NFC_AddOrUpdateCardToWhitelist(g_ws1850_card_info.protocol,
                                                     g_ws1850_card_info.uid,
                                                     g_ws1850_card_info.uid_len);
            g_app_nfc_biz_status.learn_mode = false;
        }
    }

    /* 根据卡片匹配结果选择对应的防抖阈值。 */
    current_state = App_NFC_EvaluateCardMatch(&g_ws1850_card_info);
    if (current_state == APP_NFC_AUTH_MATCH) {
        threshold = WS1850_MATCH_DEBOUNCE_COUNT;
    } else if (current_state == APP_NFC_AUTH_UNMATCH) {
        threshold = WS1850_UNMATCH_DEBOUNCE_COUNT;
    }

    /* 无卡时清空候选状态，并将正式鉴权状态回到空闲。 */
    if (current_state == APP_NFC_AUTH_IDLE) {
        s_nfc_candidate_state = APP_NFC_AUTH_IDLE;
        s_nfc_candidate_count = 0U;
        g_app_nfc_biz_status.auth_state = APP_NFC_AUTH_IDLE;
    } else {
        /* 有卡时累计连续相同结果的次数，达到阈值后才认定状态变化。 */
        if (current_state != s_nfc_candidate_state) {
            s_nfc_candidate_state = current_state;
            s_nfc_candidate_count = 1U;
        } else if (s_nfc_candidate_count < 0xFFU) {
            s_nfc_candidate_count++;
        }

        if ((threshold > 0U) &&
            (s_nfc_candidate_count >= threshold) &&
            (g_app_nfc_biz_status.auth_state != current_state)) {
            g_app_nfc_biz_status.auth_state = current_state;

            /* 正式状态变化时产生一次事件，并打开对应提示命令脉冲。 */
            if (current_state == APP_NFC_AUTH_MATCH) {
                s_nfc_pending_event = APP_NFC_EVENT_MATCH;
                g_app_nfc_biz_status.match_cmd_active = true;
                g_app_nfc_biz_status.unmatch_cmd_active = false;
                s_nfc_match_cmd_until_ms = now_ms + WS1850_CMD_PULSE_MS;
            } else {
                s_nfc_pending_event = APP_NFC_EVENT_UNMATCH;
                g_app_nfc_biz_status.unmatch_cmd_active = true;
                g_app_nfc_biz_status.match_cmd_active = false;
                s_nfc_unmatch_cmd_until_ms = now_ms + WS1850_CMD_PULSE_MS;
            }
        }
    }

    /* 提示命令为短脉冲信号，到期后自动清除。 */
    if (g_app_nfc_biz_status.match_cmd_active &&
        App_NFC_TimeExpired(now_ms, s_nfc_match_cmd_until_ms)) {
        g_app_nfc_biz_status.match_cmd_active = false;
    }
    if (g_app_nfc_biz_status.unmatch_cmd_active &&
        App_NFC_TimeExpired(now_ms, s_nfc_unmatch_cmd_until_ms)) {
        g_app_nfc_biz_status.unmatch_cmd_active = false;
    }
}

/**
 * @brief 进入 NFC 学习卡模式。
 * @note 设置学习超时时间，实际写卡由 App_NFC_Task() 在检测到卡片后完成。
 */
void App_NFC_EnterLearnMode(void)
{
    g_app_nfc_biz_status.learn_mode = true;
    g_app_nfc_biz_status.learn_deadline_ms = sys_tick_1ms + WS1850_LEARN_MODE_TIMEOUT_MS;
}

/**
 * @brief 退出 NFC 学习卡模式。
 */
void App_NFC_ExitLearnMode(void)
{
    g_app_nfc_biz_status.learn_mode = false;
}

/**
 * @brief 清空 NFC 白名单并写回 Flash。
 * @note 同时复位鉴权状态、防抖状态和提示命令状态。
 */
void App_NFC_ClearWhitelist(void)
{
    App_NFC_ClearWhitelistSlots();
    (void)App_NFC_SaveWhitelistToFlash();
    g_app_nfc_biz_status.auth_state = APP_NFC_AUTH_IDLE;
    g_app_nfc_biz_status.match_cmd_active = false;
    g_app_nfc_biz_status.unmatch_cmd_active = false;
    s_nfc_candidate_state = APP_NFC_AUTH_IDLE;
    s_nfc_candidate_count = 0U;
}

/**
 * @brief 查询当前卡片鉴权是否匹配。
 * @retval true 当前正式鉴权状态为匹配。
 * @retval false 当前正式鉴权状态不是匹配。
 */
bool App_NFC_IsCardMatched(void)
{
    return (g_app_nfc_biz_status.auth_state == APP_NFC_AUTH_MATCH);
}

/**
 * @brief 查询当前卡片鉴权是否未匹配。
 * @retval true 当前正式鉴权状态为未匹配。
 * @retval false 当前正式鉴权状态不是未匹配。
 */
bool App_NFC_IsCardUnmatched(void)
{
    return (g_app_nfc_biz_status.auth_state == APP_NFC_AUTH_UNMATCH);
}

/**
 * @brief 读取并清除一个 NFC 业务事件。
 * @retval App_NFC_Event_t 本次读取到的事件。
 */
App_NFC_Event_t App_NFC_PopEvent(void)
{
    App_NFC_Event_t ev = s_nfc_pending_event;
    s_nfc_pending_event = APP_NFC_EVENT_NONE;
    return ev;
}

/**
 * @brief 获取当前白名单有效卡数量。
 * @retval uint8_t 当前有效白名单卡数量。
 */
uint8_t App_NFC_GetWhitelistCount(void)
{
    return g_app_nfc_biz_status.slot_count;
}

/**
 * @brief 获取白名单卡槽数组。
 * @retval const App_NFC_WhitelistSlot_t* 白名单数组首地址。
 */
const App_NFC_WhitelistSlot_t *App_NFC_GetWhitelistSlots(void)
{
    return s_nfc_whitelist;
}

#else

/* 未启用 WS1850 NFC 功能时，保留同名接口，避免上层条件编译分散。 */
App_NFC_BizStatus_t g_app_nfc_biz_status = {0};

/**
 * @brief NFC 关闭配置下的空初始化接口。
 */
void App_NFC_Init(void) {}

/**
 * @brief NFC 关闭配置下的空周期任务。
 */
void App_NFC_Task(void) {}

void App_NFC_EnterLearnMode(void) {}
void App_NFC_ExitLearnMode(void) {}
void App_NFC_ClearWhitelist(void) {}
bool App_NFC_IsCardMatched(void) { return false; }
bool App_NFC_IsCardUnmatched(void) { return false; }
App_NFC_Event_t App_NFC_PopEvent(void) { return APP_NFC_EVENT_NONE; }
uint8_t App_NFC_GetWhitelistCount(void) { return 0U; }
const App_NFC_WhitelistSlot_t *App_NFC_GetWhitelistSlots(void) { return NULL; }

#endif
