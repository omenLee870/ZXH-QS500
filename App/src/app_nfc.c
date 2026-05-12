#include "app_nfc.h"
#include "drv_ws1850.h"
#include "bsp_flash.h"

#include <stddef.h>
#include <string.h>

extern volatile uint32_t sys_tick_1ms;

#if FEATURE_QS500_NFC_WS1850
#ifndef WS1850_LEARN_MODE_TIMEOUT_MS
#define WS1850_LEARN_MODE_TIMEOUT_MS    (30000U)
#endif
#ifndef WS1850_MATCH_DEBOUNCE_COUNT
#define WS1850_MATCH_DEBOUNCE_COUNT     (3U)
#endif
#ifndef WS1850_UNMATCH_DEBOUNCE_COUNT
#define WS1850_UNMATCH_DEBOUNCE_COUNT   (3U)
#endif
#ifndef WS1850_CMD_PULSE_MS
#define WS1850_CMD_PULSE_MS             (300U)
#endif

#define APP_NFC_STORE_MAGIC              (0x3143464EU) /* "NFC1" */
#define APP_NFC_STORE_VERSION            (0x01U)
#define APP_NFC_STORE_SLOT_SIZE          (16U)
#define APP_NFC_STORE_HEADER_SIZE        (8U)
#define APP_NFC_STORE_SLOT_OFFSET(idx)   (APP_NFC_STORE_HEADER_SIZE + ((idx) * APP_NFC_STORE_SLOT_SIZE))
#define APP_NFC_STORE_CRC_OFFSET         (APP_NFC_STORE_SLOT_OFFSET(APP_NFC_WHITELIST_SLOT_MAX))
#define APP_NFC_STORE_TOTAL_SIZE         (APP_NFC_STORE_CRC_OFFSET + 2U)

App_NFC_BizStatus_t g_app_nfc_biz_status = {0};

static App_NFC_WhitelistSlot_t s_nfc_whitelist[APP_NFC_WHITELIST_SLOT_MAX] = {0};
static uint8_t s_nfc_store_buf[APP_NFC_STORE_TOTAL_SIZE] = {0};
static App_NFC_AuthState_t s_nfc_candidate_state = APP_NFC_AUTH_IDLE;
static App_NFC_Event_t s_nfc_pending_event = APP_NFC_EVENT_NONE;
static uint8_t s_nfc_candidate_count = 0U;
static uint32_t s_nfc_match_cmd_until_ms = 0U;
static uint32_t s_nfc_unmatch_cmd_until_ms = 0U;

static bool App_NFC_TimeExpired(uint32_t now_ms, uint32_t deadline_ms)
{
    return ((int32_t)(now_ms - deadline_ms) >= 0);
}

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

static bool App_NFC_UidEqual(const uint8_t *a_uid, uint8_t a_len, const uint8_t *b_uid, uint8_t b_len)
{
    if ((a_uid == NULL) || (b_uid == NULL)) return false;
    if (a_len != b_len) return false;
    if (a_len == 0U) return false;
    if (a_len > APP_NFC_UID_MAX_LEN) return false;
    return (memcmp(a_uid, b_uid, a_len) == 0);
}

static void App_NFC_ClearWhitelistSlots(void)
{
    memset(s_nfc_whitelist, 0, sizeof(s_nfc_whitelist));
    g_app_nfc_biz_status.slot_count = 0U;
    g_app_nfc_biz_status.next_overwrite_slot = 0U;
}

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

static int8_t App_NFC_FindEmptySlot(void)
{
    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        if (!s_nfc_whitelist[i].valid) {
            return (int8_t)i;
        }
    }

    return -1;
}

static void App_NFC_SerializeStore(uint8_t *buf)
{
    uint8_t offset = 0U;

    memset(buf, 0, APP_NFC_STORE_TOTAL_SIZE);
    buf[offset++] = (uint8_t)(APP_NFC_STORE_MAGIC & 0xFFU);
    buf[offset++] = (uint8_t)((APP_NFC_STORE_MAGIC >> 8U) & 0xFFU);
    buf[offset++] = (uint8_t)((APP_NFC_STORE_MAGIC >> 16U) & 0xFFU);
    buf[offset++] = (uint8_t)((APP_NFC_STORE_MAGIC >> 24U) & 0xFFU);
    buf[offset++] = (uint8_t)APP_NFC_STORE_VERSION;
    buf[offset++] = g_app_nfc_biz_status.slot_count;
    buf[offset++] = g_app_nfc_biz_status.next_overwrite_slot;
    buf[offset++] = 0U;

    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        uint8_t base = (uint8_t)APP_NFC_STORE_SLOT_OFFSET(i);
        buf[base + 0U] = s_nfc_whitelist[i].valid ? 1U : 0U;
        buf[base + 1U] = s_nfc_whitelist[i].protocol;
        buf[base + 2U] = s_nfc_whitelist[i].uid_len;
        memcpy(&buf[base + 4U], s_nfc_whitelist[i].uid, APP_NFC_UID_MAX_LEN);
    }

    {
        uint16_t crc = App_NFC_Crc16(buf, APP_NFC_STORE_CRC_OFFSET);
        buf[APP_NFC_STORE_CRC_OFFSET] = (uint8_t)(crc & 0xFFU);
        buf[APP_NFC_STORE_CRC_OFFSET + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    }
}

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

    App_NFC_ClearWhitelistSlots();
    g_app_nfc_biz_status.next_overwrite_slot = buf[6];

    for (uint8_t i = 0U; i < APP_NFC_WHITELIST_SLOT_MAX; i++) {
        uint8_t base = (uint8_t)APP_NFC_STORE_SLOT_OFFSET(i);
        uint8_t uid_len = buf[base + 2U];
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

static bool App_NFC_SaveWhitelistToFlash(void)
{
    App_NFC_RecountSlots();
    App_NFC_SerializeStore(s_nfc_store_buf);
    return (BSP_Flash_WriteBytes(BSP_FLASH_USER_START_ADDR, s_nfc_store_buf, APP_NFC_STORE_TOTAL_SIZE) == BSP_FLASH_OK);
}

static bool App_NFC_AddOrUpdateCardToWhitelist(uint8_t protocol, const uint8_t *uid, uint8_t uid_len)
{
    int8_t slot = -1;

    if ((uid == NULL) || (uid_len == 0U) || (uid_len > APP_NFC_UID_MAX_LEN)) {
        return false;
    }

    slot = App_NFC_FindSlotByUid(uid, uid_len, protocol);
    if (slot < 0) {
        slot = App_NFC_FindEmptySlot();
    }
    if (slot < 0) {
        slot = (int8_t)g_app_nfc_biz_status.next_overwrite_slot;
        g_app_nfc_biz_status.next_overwrite_slot =
            (uint8_t)((g_app_nfc_biz_status.next_overwrite_slot + 1U) % APP_NFC_WHITELIST_SLOT_MAX);
    }

    s_nfc_whitelist[(uint8_t)slot].valid = true;
    s_nfc_whitelist[(uint8_t)slot].protocol = protocol;
    s_nfc_whitelist[(uint8_t)slot].uid_len = uid_len;
    memset(s_nfc_whitelist[(uint8_t)slot].uid, 0, APP_NFC_UID_MAX_LEN);
    memcpy(s_nfc_whitelist[(uint8_t)slot].uid, uid, uid_len);
    App_NFC_RecountSlots();
    return App_NFC_SaveWhitelistToFlash();
}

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

void App_NFC_Task(void)
{
    uint32_t now_ms = sys_tick_1ms;
    App_NFC_AuthState_t current_state = APP_NFC_AUTH_IDLE;
    uint8_t threshold = 1U;

    if (g_app_nfc_biz_status.learn_mode &&
        App_NFC_TimeExpired(now_ms, g_app_nfc_biz_status.learn_deadline_ms)) {
        g_app_nfc_biz_status.learn_mode = false;
    }

    if (g_app_nfc_biz_status.learn_mode && g_ws1850_card_info.present) {
        if ((g_ws1850_card_info.uid_len > 0U) && (g_ws1850_card_info.uid_len <= APP_NFC_UID_MAX_LEN)) {
            (void)App_NFC_AddOrUpdateCardToWhitelist(g_ws1850_card_info.protocol,
                                                     g_ws1850_card_info.uid,
                                                     g_ws1850_card_info.uid_len);
            g_app_nfc_biz_status.learn_mode = false;
        }
    }

    current_state = App_NFC_EvaluateCardMatch(&g_ws1850_card_info);
    if (current_state == APP_NFC_AUTH_MATCH) {
        threshold = WS1850_MATCH_DEBOUNCE_COUNT;
    } else if (current_state == APP_NFC_AUTH_UNMATCH) {
        threshold = WS1850_UNMATCH_DEBOUNCE_COUNT;
    }

    if (current_state == APP_NFC_AUTH_IDLE) {
        s_nfc_candidate_state = APP_NFC_AUTH_IDLE;
        s_nfc_candidate_count = 0U;
        g_app_nfc_biz_status.auth_state = APP_NFC_AUTH_IDLE;
    } else {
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

    if (g_app_nfc_biz_status.match_cmd_active &&
        App_NFC_TimeExpired(now_ms, s_nfc_match_cmd_until_ms)) {
        g_app_nfc_biz_status.match_cmd_active = false;
    }
    if (g_app_nfc_biz_status.unmatch_cmd_active &&
        App_NFC_TimeExpired(now_ms, s_nfc_unmatch_cmd_until_ms)) {
        g_app_nfc_biz_status.unmatch_cmd_active = false;
    }
}

void App_NFC_EnterLearnMode(void)
{
    g_app_nfc_biz_status.learn_mode = true;
    g_app_nfc_biz_status.learn_deadline_ms = sys_tick_1ms + WS1850_LEARN_MODE_TIMEOUT_MS;
}

void App_NFC_ExitLearnMode(void)
{
    g_app_nfc_biz_status.learn_mode = false;
}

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

bool App_NFC_IsCardMatched(void)
{
    return (g_app_nfc_biz_status.auth_state == APP_NFC_AUTH_MATCH);
}

bool App_NFC_IsCardUnmatched(void)
{
    return (g_app_nfc_biz_status.auth_state == APP_NFC_AUTH_UNMATCH);
}

App_NFC_Event_t App_NFC_PopEvent(void)
{
    App_NFC_Event_t ev = s_nfc_pending_event;
    s_nfc_pending_event = APP_NFC_EVENT_NONE;
    return ev;
}

uint8_t App_NFC_GetWhitelistCount(void)
{
    return g_app_nfc_biz_status.slot_count;
}

const App_NFC_WhitelistSlot_t *App_NFC_GetWhitelistSlots(void)
{
    return s_nfc_whitelist;
}

#else

App_NFC_BizStatus_t g_app_nfc_biz_status = {0};

void App_NFC_Init(void) {}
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
