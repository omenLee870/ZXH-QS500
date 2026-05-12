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

extern WS1850_Status_t g_ws1850_status;

void Drv_WS1850_Init(void);
void Drv_WS1850_Task(void);
bool Drv_WS1850_ReadReg(uint8_t reg_addr, uint8_t *reg_val);
bool Drv_WS1850_WriteReg(uint8_t reg_addr, uint8_t reg_val);

#endif
