#ifndef __ERROR_STATE_H
#define __ERROR_STATE_H

#include <stdint.h>

typedef enum {
    DASH_ERR_NONE = 0,
    DASH_ERR_E1_YXT_OFFLINE = 1,
} DashErrorState_t;

extern volatile DashErrorState_t g_dash_error_state;

#endif
