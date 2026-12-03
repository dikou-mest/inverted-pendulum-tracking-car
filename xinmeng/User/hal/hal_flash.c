#include "hal_flash.h"
#include "app_config.h"
#include <string.h>

typedef struct
{
    uint32_t magic;
    uint32_t version;
    ctrl_params_t params;
    uint32_t checksum;
} flash_param_record_t;

#define FLASH_RECORD_VER 2U

static uint32_t calc_checksum(const uint32_t *words, uint32_t word_count)
{
    uint32_t sum = 0xA5A55A5AUL;
    for (uint32_t i = 0; i < word_count; i++)
    {
        sum ^= (words[i] + (i * 0x9E3779B9UL));
    }
    return sum;
}

uint8_t hal_flash_load_params(ctrl_params_t *params)
{
    if (params == NULL)
    {
        return 0U;
    }

    flash_param_record_t rec;
    memcpy(&rec, (const void *)FLASH_PARAM_PAGE_ADDR, sizeof(rec));

    if (rec.magic != FLASH_PARAM_MAGIC || rec.version != FLASH_RECORD_VER)
    {
        return 0U;
    }

    uint32_t word_cnt = (uint32_t)(sizeof(rec) - sizeof(uint32_t)) / 4U;
    if (calc_checksum((const uint32_t *)&rec, word_cnt) != rec.checksum)
    {
        return 0U;
    }

    *params = rec.params;
    return 1U;
}

uint8_t hal_flash_save_params(const ctrl_params_t *params)
{
    if (params == NULL)
    {
        return 0U;
    }

    flash_param_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic = FLASH_PARAM_MAGIC;
    rec.version = FLASH_RECORD_VER;
    rec.params = *params;

    uint32_t word_cnt = (uint32_t)(sizeof(rec) - sizeof(uint32_t)) / 4U;
    rec.checksum = calc_checksum((const uint32_t *)&rec, word_cnt);

    FLASH_EraseInitTypeDef erase = { 0 };
    uint32_t page_error = 0U;

    HAL_FLASH_Unlock();

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = FLASH_PARAM_PAGE_ADDR;
    erase.NbPages = 1U;

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0U;
    }

    const uint32_t *words = (const uint32_t *)&rec;
    uint32_t total_words = (uint32_t)sizeof(rec) / 4U;
    for (uint32_t i = 0; i < total_words; i++)
    {
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                              FLASH_PARAM_PAGE_ADDR + i * 4U,
                              words[i]) != HAL_OK)
        {
            HAL_FLASH_Lock();
            return 0U;
        }
    }

    HAL_FLASH_Lock();
    return 1U;
}
