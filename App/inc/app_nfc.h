#ifndef __APP_NFC_H
#define __APP_NFC_H

#include <stdbool.h>
#include <stdint.h>

#include "sys_config.h"

#define APP_NFC_UID_MAX_LEN            (10U)
#define APP_NFC_WHITELIST_SLOT_MAX     (5U)

typedef struct {
    bool valid;
    uint8_t protocol;
    uint8_t uid_len;
    uint8_t uid[APP_NFC_UID_MAX_LEN];
} App_NFC_WhitelistSlot_t;

typedef enum {
    APP_NFC_AUTH_IDLE = 0,
    APP_NFC_AUTH_MATCH = 1,
    APP_NFC_AUTH_UNMATCH = 2
} App_NFC_AuthState_t;

typedef enum {
    APP_NFC_EVENT_NONE = 0,
    APP_NFC_EVENT_MATCH = 1,
    APP_NFC_EVENT_UNMATCH = 2
} App_NFC_Event_t;

typedef struct {
    bool learn_mode;
    uint32_t learn_deadline_ms;
    uint8_t slot_count;
    uint8_t next_overwrite_slot;
    App_NFC_AuthState_t auth_state;
    bool match_cmd_active;
    bool unmatch_cmd_active;
} App_NFC_BizStatus_t;

extern App_NFC_BizStatus_t g_app_nfc_biz_status;

void App_NFC_Init(void);
void App_NFC_Task(void);
void App_NFC_EnterLearnMode(void);
void App_NFC_ExitLearnMode(void);
void App_NFC_ClearWhitelist(void);
bool App_NFC_IsCardMatched(void);
bool App_NFC_IsCardUnmatched(void);
App_NFC_Event_t App_NFC_PopEvent(void);
uint8_t App_NFC_GetWhitelistCount(void);
const App_NFC_WhitelistSlot_t *App_NFC_GetWhitelistSlots(void);

#endif
