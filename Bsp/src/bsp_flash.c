#include "bsp_flash.h"

#include <string.h>

static uint32_t s_page_cache_words[BSP_FLASH_PAGE_SIZE / 4U];

static bool bsp_flash_is_word_aligned(uint32_t addr)
{
    return ((addr & 0x03U) == 0U);
}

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

uint32_t BSP_Flash_GetPageSize(void)
{
    return BSP_FLASH_PAGE_SIZE;
}

uint32_t BSP_Flash_GetUserStart(void)
{
    return BSP_FLASH_USER_START_ADDR;
}

uint32_t BSP_Flash_GetUserEnd(void)
{
    return BSP_FLASH_USER_END_ADDR;
}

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

    for (uint32_t i = 0U; i < word_count; i++) {
        if (STD_OK != std_flash_word_program(addr + (i << 2U), data[i])) {
            std_flash_lock();
            return BSP_FLASH_ERR_HW;
        }
    }

    std_flash_lock();
    return BSP_FLASH_OK;
}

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

    while (remain > 0U) {
        uint32_t page_base = cur_addr - (cur_addr % BSP_FLASH_PAGE_SIZE);
        uint32_t page_off = cur_addr - page_base;
        uint32_t chunk = BSP_FLASH_PAGE_SIZE - page_off;
        uint8_t *page_bytes = (uint8_t *)s_page_cache_words;

        if (chunk > remain) {
            chunk = remain;
        }

        memcpy(page_bytes, (const void *)page_base, BSP_FLASH_PAGE_SIZE);
        memcpy(&page_bytes[page_off], data, chunk);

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
