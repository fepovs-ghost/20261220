#ifndef __CALIB_FLASH_H
#define __CALIB_FLASH_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t magic;
    uint32_t version;
    float    volt_zero_adc;  /* 电压零点偏移（原始 ADC 码） */
    float    volt_gain;      /* 电压增益校准系数（默认 1.0） */
    float    res_zero_ohm;   /* 电阻表笔零点阻值（Ω，默认 0.0） */
    float    res_gain;       /* 电阻增益校准系数（默认 1.0） */
    uint32_t checksum;
} MeterCalib_t;

void Calib_SetDefaults(MeterCalib_t *cfg);
bool Calib_Load(MeterCalib_t *cfg);
bool Calib_Save(const MeterCalib_t *cfg);
bool Calib_ResetAndSave(MeterCalib_t *cfg);

#endif /* __CALIB_FLASH_H */
