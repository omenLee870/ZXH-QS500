/**
 * @file bsp_flash.c
 * @brief BSP Flash 参数区读写封装。
 * @note 该模块只允许访问 target 配置指定的业务参数区，并通过整页缓存实现任意字节写入。
 */
#include "bsp_flash.h"

#include <string.h>

/* 页缓存：Flash 擦除粒度为页，写少量字节时先缓存整页，修改后再整页写回。 */
static uint32_t s_page_cache_words[BSP_FLASH_PAGE_SIZE / 4U];

/**
 * @brief 判断地址是否按 32bit 字对齐。
 * @param addr 待检查地址。
 * @retval true 地址 4 字节对齐。
 * @retval false 地址未 4 字节对齐。
 */
static bool bsp_flash_is_word_aligned(uint32_t addr)
{
    return ((addr & 0x03U) == 0U);
}

/**
 * @brief 检查访问范围是否完全落在业务 Flash 参数区内。
 * @param addr 起始地址。
 * @param len 访问长度，单位字节。
 * @retval true 地址范围合法。
 * @retval false 地址范围为空、越界或发生加法回绕。
 */
bool BSP_Flash_IsRangeValid(uint32_t addr, uint32_t len)
{
    uint32_t end_addr = 0U;

    if (len == 0U) {
        return false;
    }

    if (addr < BSP_FLASH_USER_START_ADDR) {
        return false;
    }

    end_addr = addr + len;
    if (end_addr < addr) {
        return false;
    }

    if (end_addr > BSP_FLASH_USER_END_ADDR) {
        return false;
    }

    return true;
}

/**
 * @brief 获取 Flash 页大小。
 * @retval uint32_t 页大小，单位字节。
 */
uint32_t BSP_Flash_GetPageSize(void)
{
    return BSP_FLASH_PAGE_SIZE;
}

/**
 * @brief 获取业务参数区起始地址。
 * @retval uint32_t 起始地址。
 */
uint32_t BSP_Flash_GetUserStart(void)
{
    return BSP_FLASH_USER_START_ADDR;
}

/**
 * @brief 获取业务参数区结束地址。
 * @retval uint32_t 结束地址，采用左闭右开区间的末尾地址。
 */
uint32_t BSP_Flash_GetUserEnd(void)
{
    return BSP_FLASH_USER_END_ADDR;
}

/**
 * @brief 从业务参数区读取字节数据。
 * @param addr Flash 起始地址。
 * @param buf 输出缓冲区。
 * @param len 读取长度，单位字节。
 * @retval bsp_flash_status_t 执行结果。
 */
bsp_flash_status_t BSP_Flash_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    if ((buf == NULL) || (len == 0U)) {
        return BSP_FLASH_ERR_PARAM;
    }

    if (!BSP_Flash_IsRangeValid(addr, len)) {
        return BSP_FLASH_ERR_RANGE;
    }

    memcpy(buf, (const void *)addr, len);
    return BSP_FLASH_OK;
}

/**
 * @brief 擦除业务参数区内的一个 Flash 页。
 * @param page_addr 页起始地址，必须按 BSP_FLASH_PAGE_SIZE 对齐。
 * @retval bsp_flash_status_t 执行结果。
 */
bsp_flash_status_t BSP_Flash_ErasePage(uint32_t page_addr)
{
    if ((page_addr < BSP_FLASH_USER_START_ADDR) || (page_addr >= BSP_FLASH_USER_END_ADDR)) {
        return BSP_FLASH_ERR_RANGE;
    }

    if ((page_addr % BSP_FLASH_PAGE_SIZE) != 0U) {
        return BSP_FLASH_ERR_ALIGN;
    }

    std_flash_clear_flag(FLASH_FLAG_EOP | FLASH_FLAG_WRPERR);
    std_flash_unlock();

    if (STD_OK != std_flash_erase(FLASH_MODE_PAGE_ERASE, page_addr)) {
        std_flash_lock();
        return BSP_FLASH_ERR_HW;
    }

    std_flash_lock();
    return BSP_FLASH_OK;
}

/**
 * @brief 按 32bit 字写入 Flash。
 * @param addr 写入起始地址，必须 4 字节对齐。
 * @param data 待写入字数组。
 * @param word_count 写入字数量。
 * @retval bsp_flash_status_t 执行结果。
 * @note 调用方需保证目标地址所在 Flash 已擦除，本函数不自动擦页。
 */
bsp_flash_status_t BSP_Flash_WriteWords(uint32_t addr, const uint32_t *data, uint32_t word_count)
{
    uint32_t len = 0U;

    if ((data == NULL) || (word_count == 0U)) {
        return BSP_FLASH_ERR_PARAM;
    }

    if (!bsp_flash_is_word_aligned(addr)) {
        return BSP_FLASH_ERR_ALIGN;
    }

    len = word_count << 2U;
    if (!BSP_Flash_IsRangeValid(addr, len)) {
        return BSP_FLASH_ERR_RANGE;
    }

    std_flash_clear_flag(FLASH_FLAG_EOP | FLASH_FLAG_WRPERR);
    std_flash_unlock();

    /* Flash 编程按字进行，一旦任意一个字写入失败，立即锁回 Flash 并返回硬件错误。 */
    for (uint32_t i = 0U; i < word_count; i++) {
        if (STD_OK != std_flash_word_program(addr + (i << 2U), data[i])) {
            std_flash_lock();
            return BSP_FLASH_ERR_HW;
        }
    }

    std_flash_lock();
    return BSP_FLASH_OK;
}

/**
 * @brief 按字节写入业务参数区。
 * @param addr 写入起始地址。
 * @param data 待写入数据。
 * @param len 写入长度，单位字节。
 * @retval bsp_flash_status_t 执行结果。
 * @note Flash 只能按页擦除、按字写入；本函数通过“读整页-改缓存-擦页-整页写回”
 *       支持任意地址和任意长度的字节写入。
 */
bsp_flash_status_t BSP_Flash_WriteBytes(uint32_t addr, const uint8_t *data, uint32_t len)
{
    uint32_t cur_addr = addr;
    uint32_t remain = len;

    if ((data == NULL) || (len == 0U)) {
        return BSP_FLASH_ERR_PARAM;
    }

    if (!BSP_Flash_IsRangeValid(addr, len)) {
        return BSP_FLASH_ERR_RANGE;
    }

    /* 逐页处理，允许一次写入跨越多个 Flash 页。 */
    while (remain > 0U) {
        uint32_t page_base = cur_addr - (cur_addr % BSP_FLASH_PAGE_SIZE);
        uint32_t page_off = cur_addr - page_base;
        uint32_t chunk = BSP_FLASH_PAGE_SIZE - page_off;
        uint8_t *page_bytes = (uint8_t *)s_page_cache_words;

        if (chunk > remain) {
            chunk = remain;
        }

        /* 先把整页原内容读入 RAM，再覆盖本次需要更新的片段。 */
        memcpy(page_bytes, (const void *)page_base, BSP_FLASH_PAGE_SIZE);
        memcpy(&page_bytes[page_off], data, chunk);

        /* Flash 更新必须先擦除整页，再把修改后的整页镜像写回。 */
        if (BSP_Flash_ErasePage(page_base) != BSP_FLASH_OK) {
            return BSP_FLASH_ERR_HW;
        }

        if (BSP_Flash_WriteWords(page_base, s_page_cache_words, BSP_FLASH_PAGE_SIZE >> 2U) != BSP_FLASH_OK) {
            return BSP_FLASH_ERR_HW;
        }

        cur_addr += chunk;
        data += chunk;
        remain -= chunk;
    }

    return BSP_FLASH_OK;
}
