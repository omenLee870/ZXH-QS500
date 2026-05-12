#ifndef __APP_WORK_H
#define __APP_WORK_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    APP_WORK_MODE_OFF = 0,
    APP_WORK_MODE_LEARN_CARD = 1,
    APP_WORK_MODE_WORK = 2,
    APP_WORK_MODE_ERROR = 3
} App_Work_Mode_t;

typedef struct {
    App_Work_Mode_t mode;
    App_Work_Mode_t prev_mode;
    uint32_t mode_enter_ms;
} App_Work_Status_t;

extern App_Work_Status_t g_app_work_status;

void App_Work_Init(void);
void App_Work_Task(void);
App_Work_Mode_t App_Work_GetMode(void);
bool App_Work_IsMode(App_Work_Mode_t mode);
void App_Work_RequestEnterLearnMode(void);
void App_Work_RequestExitLearnMode(void);

#endif
