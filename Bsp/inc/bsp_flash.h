#ifndef __BSP_FLASH_H
#define __BSP_FLASH_H

#include "ciu32f003_std.h"
#include "sys_config.h"
#include <stdbool.h>
#include <stdint.h>

/* 默认按 CIU32F003 页大小 512Bytes；可在 target_xxx.h 覆盖 */
#ifndef BSP_FLASH_PAGE_SIZE
#define BSP_FLASH_PAGE_SIZE             (512U)
#endif

/* 默认给业务参数预留末尾 1 页（24KB器件末页 0x5E00~0x5FFF）；可在 target_xxx.h 覆盖 */
#ifndef BSP_FLASH_USER_START_ADDR
#define BSP_FLASH_USER_START_ADDR       (0x00005E00UL)
#endif

#ifndef BSP_FLASH_USER_SIZE
#define BSP_FLASH_USER_SIZE             (BSP_FLASH_PAGE_SIZE)
#endif

#define BSP_FLASH_USER_END_ADDR         (BSP_FLASH_USER_START_ADDR + BSP_FLASH_USER_SIZE)

typedef enum {
    BSP_FLASH_OK = 0,
    BSP_FLASH_ERR_PARAM = 1,
    BSP_FLASH_ERR_ALIGN = 2,
    BSP_FLASH_ERR_RANGE = 3,
    BSP_FLASH_ERR_HW = 4
} bsp_flash_status_t;

/* 基础接口 */
bsp_flash_status_t BSP_Flash_Read(uint32_t addr, uint8_t *buf, uint32_t len);
bsp_flash_status_t BSP_Flash_ErasePage(uint32_t page_addr);
bsp_flash_status_t BSP_Flash_WriteWords(uint32_t addr, const uint32_t *data, uint32_t word_count);
bsp_flash_status_t BSP_Flash_WriteBytes(uint32_t addr, const uint8_t *data, uint32_t len);

/* 诊断接口 */
bool BSP_Flash_IsRangeValid(uint32_t addr, uint32_t len);
uint32_t BSP_Flash_GetPageSize(void);
uint32_t BSP_Flash_GetUserStart(void);
uint32_t BSP_Flash_GetUserEnd(void);

#endif
