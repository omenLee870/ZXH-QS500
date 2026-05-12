#ifndef __DRV_WS1850_H
#define __DRV_WS1850_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool initialized;
    bool online;
    uint8_t version;
    uint8_t last_error;
    uint32_t ok_count;
    uint32_t err_count;
} WS1850_Status_t;

typedef struct {
    bool present;
    uint8_t protocol; /* 0=none, 1=TypeA, 2=TypeB */
    uint8_t atqb[16];
    uint8_t atqb_len;
    uint8_t uid[10];
    uint8_t uid_len;
    uint8_t last_proto_status;
    uint32_t last_seen_ms;
} WS1850_CardInfo_t;

#define WS1850_PROTO_NONE             (0U)
#define WS1850_PROTO_TYPEA            (1U)
#define WS1850_PROTO_TYPEB            (2U)

extern WS1850_Status_t g_ws1850_status;
extern WS1850_CardInfo_t g_ws1850_card_info;

void Drv_WS1850_Init(void);
void Drv_WS1850_Task(void);
bool Drv_WS1850_ReadReg(uint8_t reg_addr, uint8_t *reg_val);
bool Drv_WS1850_WriteReg(uint8_t reg_addr, uint8_t reg_val);

#endif
