#ifndef __TARGET_DEFAULT_H
#define __TARGET_DEFAULT_H

/* --- 硬件/BSP配置 --- */

/* --- 驱动/协议配置 --- */
/* 一线通协议版本选择 */
#define YXT_PROTOCOL_Y34B_20221224   (1U)
#define YXT_PROTOCOL_SHARE_V11        (2U)

/* 当前默认切换为共享 1.1 协议；如需回退 Y34B，改为 YXT_PROTOCOL_Y34B_20221224 */
#ifndef YXT_PROTOCOL_SELECT
#define YXT_PROTOCOL_SELECT           YXT_PROTOCOL_SHARE_V11
#endif

/* --- 业务/APP配置 --- */

#endif
