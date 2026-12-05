/**
 * @file    hal_flash.c
 * @brief   片内 Flash 末页 (2KB, 地址 0x0807F800) 参数读写与完整性校验实现
 */
#include "hal_flash.h"
#include "app_config.h"
#include <string.h>

/**
 * @brief Flash 存储记录结构（4 字节对齐，便于按字 WORD 编程）
 */
typedef struct
{
    uint32_t magic;       /* 固定魔数 FLASH_PARAM_MAGIC ("XM19") */
    uint32_t version;     /* 结构体版本号，结构体布局改动时递增以防读旧脏数据 */
    ctrl_params_t params; /* 控制参数主体 (当前为 11 个 float = 44 字节) */
    uint32_t checksum;    /* 前面所有字的 XOR 累加校验和 */
} flash_param_record_t;

#define FLASH_RECORD_VER 2U

/**
 * @brief 计算结构体的 32 位校验和，防止掉电损坏或未初始化 Flash 被误读
 */
static uint32_t calc_checksum(const uint32_t *words, uint32_t word_count)
{
    uint32_t sum = 0xA5A55A5AUL; /* 校验和初始种子 */
    for (uint32_t i = 0; i < word_count; i++)
    {
        sum ^= (words[i] + (i * 0x9E3779B9UL));
    }
    return sum;
}

/**
 * @brief 从 Flash 末页读取并验证历史控制参数
 */
uint8_t hal_flash_load_params(ctrl_params_t *params)
{
    if (params == NULL)
    {
        return 0U;
    }

    flash_param_record_t rec; /* 从 Flash 页拷贝出的临时参数记录 */
    memcpy(&rec, (const void *)FLASH_PARAM_PAGE_ADDR, sizeof(rec));

    if (rec.magic != FLASH_PARAM_MAGIC || rec.version != FLASH_RECORD_VER)
    {
        return 0U;
    }

    uint32_t word_cnt = (uint32_t)(sizeof(rec) - sizeof(uint32_t)) / 4U; /* 参与校验的 32 位字数量（不含 checksum 本身） */
    if (calc_checksum((const uint32_t *)&rec, word_cnt) != rec.checksum)
    {
        return 0U;
    }

    *params = rec.params;
    return 1U;
}

/**
 * @brief 解锁 Flash -> 整页擦除 -> 按 32 位字写入记录 -> 上锁保护
 * @note  Flash 擦写耗时约数十毫秒，禁止在运行态高频调用，建议仅静止调参时通过 KEY4 长按触发
 */
uint8_t hal_flash_save_params(const ctrl_params_t *params)
{
    if (params == NULL)
    {
        return 0U;
    }

    flash_param_record_t rec; /* 待写入 Flash 的参数记录镜像 */
    memset(&rec, 0, sizeof(rec));
    rec.magic = FLASH_PARAM_MAGIC;
    rec.version = FLASH_RECORD_VER;
    rec.params = *params;

    uint32_t word_cnt = (uint32_t)(sizeof(rec) - sizeof(uint32_t)) / 4U; /* 不含尾字 checksum 的字长度 */
    rec.checksum = calc_checksum((const uint32_t *)&rec, word_cnt);

    FLASH_EraseInitTypeDef erase = { 0 }; /* Flash 扇区擦除配置结构体 */
    uint32_t page_error = 0U;             /* 擦除出错时的故障页地址 */

    HAL_FLASH_Unlock();

    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = FLASH_PARAM_PAGE_ADDR;
    erase.NbPages = 1U;

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK)
    {
        HAL_FLASH_Lock();
        return 0U;
    }

    const uint32_t *words = (const uint32_t *)&rec;             /* 按 32 位字视图指向记录首地址 */
    uint32_t total_words = (uint32_t)sizeof(rec) / 4U;          /* 需烧写的总 32 位字数 */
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
