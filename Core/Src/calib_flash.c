#include "calib_flash.h"
#include "meter_config.h"
#include "main.h"
#include <math.h>
#include <string.h>

#define CALIB_MAGIC    0x4D545231UL  /* "MTR1" */
#define CALIB_VERSION  2UL           /* 升级版本号，自动清除旧 24 倍硬件残留的 Flash 校准参数 */

static uint32_t Calib_CalcChecksum(const MeterCalib_t *cfg)
{
    const uint32_t *words = (const uint32_t *)cfg;
    uint32_t count = (uint32_t)(sizeof(MeterCalib_t) / sizeof(uint32_t)) - 1U;
    uint32_t sum = 0xA5A55A5AUL;
    for (uint32_t i = 0; i < count; i++) {
        sum ^= (words[i] + 0x9E3779B9UL + (sum << 6) + (sum >> 2));
    }
    return sum;
}

static bool Calib_IsValid(const MeterCalib_t *cfg)
{
    if (cfg->magic != CALIB_MAGIC || cfg->version != CALIB_VERSION) {
        return false;
    }
    if (cfg->checksum != Calib_CalcChecksum(cfg)) {
        return false;
    }
    if (!isfinite(cfg->volt_zero_adc) || cfg->volt_zero_adc < -500.0f || cfg->volt_zero_adc > 500.0f) {
        return false;
    }
    if (!isfinite(cfg->volt_gain) || cfg->volt_gain < 0.2f || cfg->volt_gain > 5.0f) {
        return false;
    }
    if (!isfinite(cfg->res_zero_ohm) || cfg->res_zero_ohm < -200.0f || cfg->res_zero_ohm > 200.0f) {
        return false;
    }
    if (!isfinite(cfg->res_gain) || cfg->res_gain < 0.2f || cfg->res_gain > 5.0f) {
        return false;
    }
    return true;
}

void Calib_SetDefaults(MeterCalib_t *cfg)
{
    cfg->magic         = CALIB_MAGIC;
    cfg->version       = CALIB_VERSION;
    cfg->volt_zero_adc = 0.0f;
    cfg->volt_gain     = 1.0f;
    cfg->res_zero_ohm  = 0.0f;
    cfg->res_gain      = 1.0f;
    cfg->checksum      = Calib_CalcChecksum(cfg);
}

bool Calib_Load(MeterCalib_t *cfg)
{
    MeterCalib_t tmp;
    memcpy(&tmp, (const void *)FLASH_CALIB_ADDR, sizeof(MeterCalib_t));
    if (Calib_IsValid(&tmp)) {
        *cfg = tmp;
        return true;
    }
    Calib_SetDefaults(cfg);
    return false;
}

bool Calib_Save(const MeterCalib_t *cfg)
{
    MeterCalib_t data = *cfg;
    data.magic    = CALIB_MAGIC;
    data.version  = CALIB_VERSION;
    data.checksum = Calib_CalcChecksum(&data);

    FLASH_EraseInitTypeDef erase = {0};
    uint32_t page_error = 0U;

    HAL_FLASH_Unlock();

    erase.TypeErase   = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = FLASH_CALIB_ADDR;
    erase.NbPages     = 1U;

    if (HAL_FLASHEx_Erase(&erase, &page_error) != HAL_OK) {
        HAL_FLASH_Lock();
        return false;
    }

    const uint32_t *words = (const uint32_t *)&data;
    uint32_t word_count   = (uint32_t)(sizeof(MeterCalib_t) / sizeof(uint32_t));
    for (uint32_t i = 0; i < word_count; i++) {
        uint32_t addr = FLASH_CALIB_ADDR + i * 4U;
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, words[i]) != HAL_OK) {
            HAL_FLASH_Lock();
            return false;
        }
    }

    HAL_FLASH_Lock();

    /* 读回校验 */
    MeterCalib_t verify;
    memcpy(&verify, (const void *)FLASH_CALIB_ADDR, sizeof(MeterCalib_t));
    return (memcmp(&verify, &data, sizeof(MeterCalib_t)) == 0);
}

bool Calib_ResetAndSave(MeterCalib_t *cfg)
{
    Calib_SetDefaults(cfg);
    return Calib_Save(cfg);
}
