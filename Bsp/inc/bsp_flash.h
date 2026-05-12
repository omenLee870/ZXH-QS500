/**
 * @file bsp_flash.h
 * @brief BSP Flash 参数区读写接口。
 */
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
    BSP_FLASH_OK = 0,          /* 操作成功 */
    BSP_FLASH_ERR_PARAM = 1,   /* 参数为空或长度为 0 */
    BSP_FLASH_ERR_ALIGN = 2,   /* 地址未按接口要求对齐 */
    BSP_FLASH_ERR_RANGE = 3,   /* 地址范围超出业务参数区 */
    BSP_FLASH_ERR_HW = 4       /* Flash 底层擦写失败 */
} bsp_flash_status_t;

/* 基础接口 */
/**
 * @brief 从业务参数区读取字节数据。
 */
bsp_flash_status_t BSP_Flash_Read(uint32_t addr, uint8_t *buf, uint32_t len);

/**
 * @brief 擦除业务参数区内指定页。
 */
bsp_flash_status_t BSP_Flash_ErasePage(uint32_t page_addr);

/**
 * @brief 按 32bit 字写入 Flash。
 */
bsp_flash_status_t BSP_Flash_WriteWords(uint32_t addr, const uint32_t *data, uint32_t word_count);

/**
 * @brief 按字节写入业务参数区，内部自动处理整页擦写。
 */
bsp_flash_status_t BSP_Flash_WriteBytes(uint32_t addr, const uint8_t *data, uint32_t len);

/* 诊断接口 */
/**
 * @brief 检查地址范围是否合法。
 */
bool BSP_Flash_IsRangeValid(uint32_t addr, uint32_t len);

/**
 * @brief 获取 Flash 页大小。
 */
uint32_t BSP_Flash_GetPageSize(void);

/**
 * @brief 获取业务参数区起始地址。
 */
uint32_t BSP_Flash_GetUserStart(void);

/**
 * @brief 获取业务参数区结束地址。
 */
uint32_t BSP_Flash_GetUserEnd(void);

#endif
