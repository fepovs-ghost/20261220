#include "meter_app.h"
#include "meter_config.h"
#include "oled_sh1106.h"
#include "calib_flash.h"
#include "keys_buzzer.h"
#include "main.h"
#include "adc.h"
#include "usart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

/* ============================================================================
 * 类型定义
 * ============================================================================ */
typedef enum {
    MODE_VOLT = 0,  /* 0~5V 直流电压（PA0 / ADC1_IN0） */
    MODE_RES  = 1,  /* 100Ω~10kΩ 电阻（PA1 / ADC1_IN1） */
    MODE_CONT = 2,  /* <50Ω 通断蜂鸣（PA1 / ADC1_IN1） */
    MODE_COUNT
} MeterMode_t;

typedef enum {
    UI_MEASURE = 0,
    UI_CAL_MENU,
    UI_CAL_V_GAIN,
    UI_CAL_R_GAIN
} UiPage_t;

typedef enum {
    RES_STATE_OK = 0,
    RES_STATE_UNDER,   /* < 100Ω（电阻档下限外） */
    RES_STATE_OVER,    /* > 10kΩ 且未开路（量程外） */
    RES_STATE_OPEN     /* 开路（ADC >= RES_OPEN_ADC_THRESH） */
} ResState_t;

typedef struct {
    float      raw_adc;
    float      pin_volt;
    float      volt_in;
    bool       volt_over;
    float      res_raw_ohm;
    float      res_cal_ohm;
    ResState_t res_state;
    bool       cont_short;
} MeasResult_t;

/* 电阻校准常用标准阻值表（Ω） */
static const float s_ref_res_table[] = {
    100.0f, 220.0f, 330.0f, 470.0f, 510.0f,
    1000.0f, 2000.0f, 3300.0f, 4700.0f, 10000.0f
};
#define REF_RES_COUNT  (sizeof(s_ref_res_table) / sizeof(s_ref_res_table[0]))

/* ============================================================================
 * 模块状态变量
 * ============================================================================ */
static MeterCalib_t s_calib;
static MeterMode_t  s_mode          = MODE_VOLT;
static UiPage_t     s_ui_page       = UI_MEASURE;
static bool         s_is_hold       = false;
static bool         s_cont_beeping  = false;

static MeasResult_t s_live_meas;
static MeasResult_t s_disp_meas;    /* HOLD 模式下冻结的显示值 */

/* 选做功能：最大 / 最小值记录（按当前模式独立追踪） */
static bool         s_minmax_valid  = false;
static float        s_min_val       = 0.0f;
static float        s_max_val       = 0.0f;

/* 校准菜单状态 */
static uint8_t      s_cal_cursor    = 0U;
static float        s_cal_v_ref     = 3.30f;
static uint8_t      s_cal_r_idx     = 5U; /* 默认 1000Ω */

/* 短提示浮窗（如保存成功提示） */
static char         s_toast_msg[48] = {0};
static uint32_t     s_toast_until   = 0U;

/* 周期调度时间戳 */
static uint32_t     s_last_meas_ms  = 0U;
static uint32_t     s_last_uart_ms  = 0U;
static uint32_t     s_last_led_ms   = 0U;

/* ============================================================================
 * 轻量化定点格式化工具（不依赖 newlib-nano -u _printf_float）
 * ============================================================================ */
static void fmt_fixed(char *buf, size_t sz, float val, uint8_t decimals)
{
    static const int32_t scales[5] = { 1, 10, 100, 1000, 10000 };
    if (decimals > 4U) decimals = 4U;

    if (!isfinite(val)) {
        snprintf(buf, sz, "NaN");
        return;
    }

    int32_t scale = scales[decimals];
    bool neg = (val < 0.0f);
    float abs_v = neg ? -val : val;
    if (abs_v > 200000.0f) abs_v = 200000.0f;

    int32_t scaled = (int32_t)(abs_v * (float)scale + 0.5f);
    int32_t ipart  = scaled / scale;
    int32_t fpart  = scaled % scale;

    if (scaled == 0) neg = false;

    const char *sign = neg ? "-" : "";
    switch (decimals) {
        case 0: snprintf(buf, sz, "%s%ld", sign, (long)ipart); break;
        case 1: snprintf(buf, sz, "%s%ld.%01ld", sign, (long)ipart, (long)fpart); break;
        case 2: snprintf(buf, sz, "%s%ld.%02ld", sign, (long)ipart, (long)fpart); break;
        case 3: snprintf(buf, sz, "%s%ld.%03ld", sign, (long)ipart, (long)fpart); break;
        default: snprintf(buf, sz, "%s%ld.%04ld", sign, (long)ipart, (long)fpart); break;
    }
}

static void UART_SendStr(const char *str)
{
    uint16_t len = (uint16_t)strlen(str);
    if (len > 0U) {
        (void)HAL_UART_Transmit(&huart1, (uint8_t *)str, len, 100);
    }
}

static void ShowToast(const char *msg, uint16_t ms)
{
    snprintf(s_toast_msg, sizeof(s_toast_msg), "%s", msg);
    s_toast_until = HAL_GetTick() + (uint32_t)ms;
}

static void ResetMinMax(void)
{
    s_minmax_valid = false;
    s_min_val = 0.0f;
    s_max_val = 0.0f;
}

static void UpdateMinMax(float val)
{
    if (!s_minmax_valid) {
        s_min_val = val;
        s_max_val = val;
        s_minmax_valid = true;
    } else {
        if (val < s_min_val) s_min_val = val;
        if (val > s_max_val) s_max_val = val;
    }
}

/* ============================================================================
 * ADC1 双通道分时采集 + 去极值均值滤波
 * ============================================================================ */
static uint16_t ADC_ReadOnce(void)
{
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK) {
        uint16_t val = (uint16_t)HAL_ADC_GetValue(&hadc1);
        HAL_ADC_Stop(&hadc1);
        return val;
    }
    HAL_ADC_Stop(&hadc1);
    return 0U;
}

static float ADC_ReadChannelTrimmedMean(uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = channel;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    (void)HAL_ADC_ConfigChannel(&hadc1, &sConfig);

    /* 切换通道后丢弃前几次哑采样，消除采样电容残余电荷串扰 */
    for (uint32_t i = 0; i < ADC_DUMMY_COUNT; i++) {
        (void)ADC_ReadOnce();
    }

    uint16_t samples[ADC_SAMPLE_COUNT];
    for (uint32_t i = 0; i < ADC_SAMPLE_COUNT; i++) {
        samples[i] = ADC_ReadOnce();
    }

    /* 简单插入排序（64 点在 72MHz 下耗时 < 50us） */
    for (uint32_t i = 1; i < ADC_SAMPLE_COUNT; i++) {
        uint16_t key = samples[i];
        int32_t j = (int32_t)i - 1;
        while (j >= 0 && samples[j] > key) {
            samples[j + 1] = samples[j];
            j--;
        }
        samples[j + 1] = key;
    }

    uint32_t sum = 0U;
    uint32_t valid_n = ADC_SAMPLE_COUNT - 2U * ADC_TRIM_COUNT;
    for (uint32_t i = ADC_TRIM_COUNT; i < (ADC_SAMPLE_COUNT - ADC_TRIM_COUNT); i++) {
        sum += samples[i];
    }
    return (float)sum / (float)valid_n;
}

/* ============================================================================
 * 物理量换算（电压 / 电阻 / 通断）
 * ============================================================================ */
static void Measure_CurrentMode(void)
{
    bool sample_volt = (s_ui_page == UI_CAL_V_GAIN) ||
                       (s_ui_page != UI_CAL_R_GAIN && s_mode == MODE_VOLT);

    if (sample_volt) {
        float raw = ADC_ReadChannelTrimmedMean(ADC_CHANNEL_0);
        float adc_corr = raw - s_calib.volt_zero_adc;
        if (adc_corr < 0.0f) adc_corr = 0.0f;

        float v_pin = (raw / ADC_FULL_SCALE) * ADC_VREF_V;
        float v_in  = (adc_corr / ADC_FULL_SCALE) * ADC_VREF_V * VOLT_DIV_RATIO * s_calib.volt_gain;

        s_live_meas.raw_adc   = raw;
        s_live_meas.pin_volt  = v_pin;
        s_live_meas.volt_in   = v_in;
        s_live_meas.volt_over = (v_in > VOLT_OVER_THRESH_V) || (raw >= (float)VOLT_ADC_SAT_THRESH);

        if (s_ui_page == UI_MEASURE && !s_is_hold && !s_live_meas.volt_over) {
            UpdateMinMax(v_in);
        }
    } else {
        /* 电阻档 & 通断档共用 PA1 (ADC1_IN1) */
        float raw = ADC_ReadChannelTrimmedMean(ADC_CHANNEL_1);
        float v_pin = (raw / ADC_FULL_SCALE) * ADC_VREF_V;

        s_live_meas.raw_adc  = raw;
        s_live_meas.pin_volt = v_pin;

        if (raw >= (float)RES_OPEN_ADC_THRESH) {
            s_live_meas.res_raw_ohm = 999999.0f;
            s_live_meas.res_cal_ohm = 999999.0f;
            s_live_meas.res_state   = RES_STATE_OPEN;
        } else {
            float denom = ADC_FULL_SCALE - raw;
            if (denom < 1.0f) denom = 1.0f;
            float r_raw = RES_REF_OHM * (raw / denom);
            float r_cal = (r_raw - s_calib.res_zero_ohm) * s_calib.res_gain;
            if (r_cal < 0.0f) r_cal = 0.0f;

            s_live_meas.res_raw_ohm = r_raw;
            s_live_meas.res_cal_ohm = r_cal;

            if (r_cal > RES_MAX_OHM) {
                s_live_meas.res_state = RES_STATE_OVER;
            } else if (r_cal < RES_MIN_OHM) {
                s_live_meas.res_state = RES_STATE_UNDER;
            } else {
                s_live_meas.res_state = RES_STATE_OK;
            }
        }

        /* 通断迟滞判断（<50Ω 响，>55Ω 停） */
        if (s_live_meas.res_state == RES_STATE_OPEN) {
            s_cont_beeping = false;
        } else if (!s_cont_beeping && s_live_meas.res_cal_ohm < CONT_ON_OHM) {
            s_cont_beeping = true;
        } else if (s_cont_beeping && s_live_meas.res_cal_ohm > CONT_OFF_OHM) {
            s_cont_beeping = false;
        }
        s_live_meas.cont_short = s_cont_beeping;

        if (s_ui_page == UI_MEASURE && !s_is_hold && s_mode == MODE_RES && s_live_meas.res_state == RES_STATE_OK) {
            UpdateMinMax(s_live_meas.res_cal_ohm);
        }
    }

    if (!s_is_hold) {
        s_disp_meas = s_live_meas;
    }

    /* 控制蜂鸣器：仅在测量页面的通断档且非 HOLD 时开启持续导通蜂鸣 */
    bool want_beep = (s_ui_page == UI_MEASURE) && (s_mode == MODE_CONT) && (!s_is_hold) && s_live_meas.cont_short;
    Buzzer_SetContinuous(want_beep);
}

/* ============================================================================
 * 串口数据输出（原始 ADC 值 + 引脚电压 + 换算值 + 校准/极值）
 * ============================================================================ */
static void Report_UART(void)
{
    char line[160];
    char s_raw[16], s_vpin[16], s_val[16], s_min[16], s_max[16], s_g[16];
    const MeasResult_t *m = s_is_hold ? &s_disp_meas : &s_live_meas;
    const char *hold_tag = s_is_hold ? "HOLD" : "RUN ";

    fmt_fixed(s_raw,  sizeof(s_raw),  m->raw_adc,  1);
    fmt_fixed(s_vpin, sizeof(s_vpin), m->pin_volt, 4);

    if (s_mode == MODE_VOLT) {
        fmt_fixed(s_val, sizeof(s_val), m->volt_in, 2);
        fmt_fixed(s_min, sizeof(s_min), s_minmax_valid ? s_min_val : 0.0f, 2);
        fmt_fixed(s_max, sizeof(s_max), s_minmax_valid ? s_max_val : 0.0f, 2);
        fmt_fixed(s_g,   sizeof(s_g),   s_calib.volt_gain, 3);
        snprintf(line, sizeof(line),
                 "[VOLT][%s] CH0_ADC=%s V_PIN=%sV V_IN=%sV%s MIN=%sV MAX=%sV G=%s\r\n",
                 hold_tag, s_raw, s_vpin, s_val,
                 m->volt_over ? "(OVR)" : "",
                 s_min, s_max, s_g);
    } else if (s_mode == MODE_RES) {
        const char *st = "OK";
        if (m->res_state == RES_STATE_OPEN)  st = "OPEN";
        else if (m->res_state == RES_STATE_OVER)  st = "OVER>10k";
        else if (m->res_state == RES_STATE_UNDER) st = "UNDER<100";

        fmt_fixed(s_val, sizeof(s_val), (m->res_state == RES_STATE_OPEN) ? 0.0f : m->res_cal_ohm, 1);
        fmt_fixed(s_min, sizeof(s_min), s_minmax_valid ? s_min_val : 0.0f, 1);
        fmt_fixed(s_max, sizeof(s_max), s_minmax_valid ? s_max_val : 0.0f, 1);
        snprintf(line, sizeof(line),
                 "[RES ][%s] CH1_ADC=%s V_PIN=%sV R_CAL=%sOhm [%s] MIN=%s MAX=%s\r\n",
                 hold_tag, s_raw, s_vpin, s_val, st, s_min, s_max);
    } else {
        fmt_fixed(s_val, sizeof(s_val), (m->res_state == RES_STATE_OPEN) ? 0.0f : m->res_cal_ohm, 1);
        snprintf(line, sizeof(line),
                 "[CONT][%s] CH1_ADC=%s V_PIN=%sV R_CAL=%sOhm [%s]\r\n",
                 hold_tag, s_raw, s_vpin, s_val,
                 (m->res_state == RES_STATE_OPEN) ? "OPEN" : (m->cont_short ? "SHORT-BEEP" : "NO-CONT"));
    }

    UART_SendStr(line);
}

/* ============================================================================
 * 辅助：格式化阻值短字符串（供 OLED 6x8 / 12x16 显示）
 * ============================================================================ */
static void FormatResCompact(char *buf, size_t sz, float ohm)
{
    char num[16];
    if (ohm >= 1000.0f) {
        fmt_fixed(num, sizeof(num), ohm / 1000.0f, 2);
        snprintf(buf, sz, "%sk%c", num, OLED_CHAR_OHM);
    } else {
        fmt_fixed(num, sizeof(num), ohm, 1);
        snprintf(buf, sz, "%s%c", num, OLED_CHAR_OHM);
    }
}

/* ============================================================================
 * OLED 页面渲染
 * ============================================================================ */
static void Render_MeasurePage(void)
{
    char line[48];
    char num1[16], num2[16];
    const MeasResult_t *m = &s_disp_meas;

    /* 1. 顶部反色状态栏（y=0..13，12x12 汉字居中） */
    OLED_FillRect(0, 0, 128, 14, true);
    if (s_mode == MODE_VOLT) {
        OLED_DrawUTF8(2, 1, "直流电压 CH0", true);
    } else if (s_mode == MODE_RES) {
        OLED_DrawUTF8(2, 1, "电阻测量 CH1", true);
    } else {
        OLED_DrawUTF8(2, 1, "通断测试 <50", true);
        OLED_DrawChar6x8(74, 3, OLED_CHAR_OHM, true);
    }
    OLED_DrawUTF8(102, 1, s_is_hold ? "保持" : "实时", true);

    /* 2. 主数值区（y=16..31，数字用 12x16 大字，中文状态用 12x12 居中） */
    if (s_mode == MODE_VOLT) {
        if (m->volt_over) {
            OLED_DrawUTF8Centered(18, "超出量程(>5V)", false);
        } else {
            fmt_fixed(num1, sizeof(num1), m->volt_in, 2);
            snprintf(line, sizeof(line), "%6s V", num1);
            OLED_DrawStr12x16(12, 16, line);
        }

        /* 副行 1：原始 ADC 与引脚电压 */
        fmt_fixed(num1, sizeof(num1), m->raw_adc, 1);
        fmt_fixed(num2, sizeof(num2), m->pin_volt, 3);
        snprintf(line, sizeof(line), "ADC:%-6s U:%sV", num1, num2);
        OLED_DrawStr6x8(0, 34, line, false);

        /* 副行 2：选做 MAX/MIN */
        if (s_minmax_valid) {
            fmt_fixed(num1, sizeof(num1), s_min_val, 2);
            fmt_fixed(num2, sizeof(num2), s_max_val, 2);
            snprintf(line, sizeof(line), "MN:%sV MX:%sV", num1, num2);
        } else {
            snprintf(line, sizeof(line), "MN:--.--  MX:--.--");
        }
        OLED_DrawStr6x8(0, 43, line, false);

        /* 底部分割线与中文操作提示 */
        OLED_DrawHLine(0, 51, 128, true);
        OLED_DrawUTF8Centered(52, "模式 保持 长按校准", false);
    } else if (s_mode == MODE_RES) {
        if (m->res_state == RES_STATE_OPEN) {
            OLED_DrawUTF8Centered(18, "开路 (OPEN)", false);
        } else if (m->res_state == RES_STATE_OVER) {
            OLED_DrawUTF8Centered(18, "超量程(>10k)", false);
        } else if (m->res_state == RES_STATE_UNDER) {
            OLED_DrawUTF8Centered(18, "偏小(<100\x7F)", false);
        } else {
            if (m->res_cal_ohm >= 1000.0f) {
                fmt_fixed(num1, sizeof(num1), m->res_cal_ohm / 1000.0f, 2);
                snprintf(line, sizeof(line), "%5s k%c", num1, OLED_CHAR_OHM);
            } else {
                fmt_fixed(num1, sizeof(num1), m->res_cal_ohm, 1);
                snprintf(line, sizeof(line), "%6s %c", num1, OLED_CHAR_OHM);
            }
            OLED_DrawStr12x16(12, 16, line);
        }

        /* 副行 1：原始 ADC 或参考阻值 */
        if (m->res_state == RES_STATE_UNDER) {
            fmt_fixed(num1, sizeof(num1), m->res_cal_ohm, 1);
            snprintf(line, sizeof(line), "R:%s%c  ADC:%d", num1, OLED_CHAR_OHM, (int)(m->raw_adc + 0.5f));
        } else {
            fmt_fixed(num1, sizeof(num1), m->raw_adc, 1);
            fmt_fixed(num2, sizeof(num2), m->pin_volt, 2);
            snprintf(line, sizeof(line), "ADC:%-6s U:%sV", num1, num2);
        }
        OLED_DrawStr6x8(0, 34, line, false);

        /* 副行 2：选做 MAX/MIN */
        if (s_minmax_valid) {
            FormatResCompact(num1, sizeof(num1), s_min_val);
            FormatResCompact(num2, sizeof(num2), s_max_val);
            snprintf(line, sizeof(line), "MN:%-7s MX:%-7s", num1, num2);
        } else {
            snprintf(line, sizeof(line), "MN:---     MX:---");
        }
        OLED_DrawStr6x8(0, 43, line, false);

        /* 底部：断电测量安全提醒 */
        OLED_DrawHLine(0, 51, 128, true);
        OLED_DrawUTF8Centered(52, "仅测断电! 长按校准", false);
    } else {
        /* 通断档 */
        if (m->res_state == RES_STATE_OPEN) {
            OLED_DrawUTF8Centered(18, "开路 (OPEN)", false);
        } else if (m->cont_short) {
            OLED_DrawUTF8Centered(18, "导通! 蜂鸣", false);
        } else {
            OLED_DrawUTF8Centered(18, "未导通", false);
        }

        if (m->res_state == RES_STATE_OPEN) {
            snprintf(line, sizeof(line), "R: OPEN   ADC:%d", (int)(m->raw_adc + 0.5f));
        } else {
            FormatResCompact(num1, sizeof(num1), m->res_cal_ohm);
            snprintf(line, sizeof(line), "R:%-7s ADC:%d", num1, (int)(m->raw_adc + 0.5f));
        }
        OLED_DrawStr6x8(0, 34, line, false);

        snprintf(line, sizeof(line), "TH:<50%c   BEEP:%s",
                 OLED_CHAR_OHM, m->cont_short ? "ON" : "OFF");
        OLED_DrawStr6x8(0, 43, line, false);

        OLED_DrawHLine(0, 51, 128, true);
        OLED_DrawUTF8Centered(52, "仅测断电! 长按校准", false);
    }
}

static void Render_CalMenuPage(void)
{
    static const char *items[6] = {
        "1.电压零点(短接0V)",
        "2.电压增益校准",
        "3.电阻零点(短接0\x7F)",
        "4.电阻增益校准",
        "5.恢复默认参数",
        "6.退出校准"
    };

    OLED_FillRect(0, 0, 128, 14, true);
    OLED_DrawUTF8(2, 1, "校准菜单 (Flash)", true);

    /* 显示 3 行 12x12 中文列表，跟随光标滚动 */
    uint8_t top = 0U;
    if (s_cal_cursor >= 3U) {
        top = (uint8_t)(s_cal_cursor - 2U);
    }
    for (uint8_t row = 0; row < 3U; row++) {
        uint8_t idx = (uint8_t)(top + row);
        if (idx >= 6U) break;
        bool sel = (idx == s_cal_cursor);
        uint8_t y = (uint8_t)(15U + row * 12U);
        if (sel) {
            OLED_FillRect(0, y, 128, 12, true);
        }
        OLED_DrawUTF8(1, y, sel ? ">" : " ", sel);
        OLED_DrawUTF8(8, y, items[idx], sel);
    }

    OLED_DrawHLine(0, 51, 128, true);
    OLED_DrawUTF8Centered(52, "上下选  确认  退出", false);
}

static void Render_CalVGainPage(void)
{
    char line[48], num1[16], num2[16];

    OLED_FillRect(0, 0, 128, 14, true);
    OLED_DrawUTF8Centered(1, "电压增益校准", true);

    fmt_fixed(num1, sizeof(num1), s_cal_v_ref, 2);
    snprintf(line, sizeof(line), "标准: %s V", num1);
    OLED_DrawUTF8(4, 16, line, false);

    fmt_fixed(num1, sizeof(num1), s_live_meas.volt_in, 2);
    snprintf(line, sizeof(line), "当前: %s V", num1);
    OLED_DrawUTF8(4, 29, line, false);

    fmt_fixed(num1, sizeof(num1), s_live_meas.raw_adc, 1);
    fmt_fixed(num2, sizeof(num2), s_calib.volt_gain, 3);
    snprintf(line, sizeof(line), "ADC:%-6s G:%s", num1, num2);
    OLED_DrawStr6x8(4, 42, line, false);

    OLED_DrawHLine(0, 51, 128, true);
    OLED_DrawUTF8Centered(52, "调值  确认保存", false);
}

static void Render_CalRGainPage(void)
{
    char line[48], num1[16], num2[16];

    OLED_FillRect(0, 0, 128, 14, true);
    OLED_DrawUTF8Centered(1, "电阻增益校准", true);

    FormatResCompact(num1, sizeof(num1), s_ref_res_table[s_cal_r_idx]);
    snprintf(line, sizeof(line), "标准: %s", num1);
    OLED_DrawUTF8(4, 16, line, false);

    if (s_live_meas.res_state == RES_STATE_OPEN) {
        snprintf(line, sizeof(line), "当前: 开路");
    } else {
        FormatResCompact(num1, sizeof(num1), s_live_meas.res_cal_ohm);
        snprintf(line, sizeof(line), "当前: %s", num1);
    }
    OLED_DrawUTF8(4, 29, line, false);

    fmt_fixed(num1, sizeof(num1), s_live_meas.raw_adc, 1);
    fmt_fixed(num2, sizeof(num2), s_calib.res_gain, 3);
    snprintf(line, sizeof(line), "ADC:%-6s G:%s", num1, num2);
    OLED_DrawStr6x8(4, 42, line, false);

    OLED_DrawHLine(0, 51, 128, true);
    OLED_DrawUTF8Centered(52, "调值  确认保存", false);
}

static void Render_OLED(void)
{
    OLED_Clear();

    switch (s_ui_page) {
        case UI_MEASURE:    Render_MeasurePage();  break;
        case UI_CAL_MENU:   Render_CalMenuPage();  break;
        case UI_CAL_V_GAIN: Render_CalVGainPage(); break;
        case UI_CAL_R_GAIN: Render_CalRGainPage(); break;
        default:            Render_MeasurePage();  break;
    }

    /* 弹出中文提示框（居中覆盖） */
    if ((int32_t)(s_toast_until - HAL_GetTick()) > 0 && s_toast_msg[0] != '\0') {
        OLED_FillRect(4, 20, 120, 24, false);
        OLED_DrawHLine(4, 20, 120, true);
        OLED_DrawHLine(4, 43, 120, true);
        for (uint8_t y = 20; y < 44; y++) {
            OLED_DrawPixel(4, y, true);
            OLED_DrawPixel(123, y, true);
        }
        OLED_DrawUTF8Centered(26, s_toast_msg, false);
    }

    OLED_Refresh();
}

/* ============================================================================
 * 校准动作实现
 * ============================================================================ */
static void DoCalib_VoltZero(void)
{
    float raw = ADC_ReadChannelTrimmedMean(ADC_CHANNEL_0);
    if (raw > 300.0f) {
        ShowToast("输入非零!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    s_calib.volt_zero_adc = raw;
    bool ok = Calib_Save(&s_calib);
    ShowToast(ok ? "电压零点已保存" : "保存失败!", 1200);
    Buzzer_BeepMs(60);

    char msg[80], s_z[16];
    fmt_fixed(s_z, sizeof(s_z), raw, 2);
    snprintf(msg, sizeof(msg), "[CAL] V_ZERO=%s ADC (%s)\r\n", s_z, ok ? "SAVED" : "FAIL");
    UART_SendStr(msg);
}

static void DoCalib_VoltGain(void)
{
    float raw = ADC_ReadChannelTrimmedMean(ADC_CHANNEL_0);
    float adc_corr = raw - s_calib.volt_zero_adc;
    if (adc_corr < 15.0f) {
        ShowToast("信号过低!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    float v_unscaled = (adc_corr / ADC_FULL_SCALE) * ADC_VREF_V * VOLT_DIV_RATIO;
    float new_gain   = s_cal_v_ref / v_unscaled;
    if (new_gain < 0.25f || new_gain > 4.0f) {
        ShowToast("超出范围!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    s_calib.volt_gain = new_gain;
    bool ok = Calib_Save(&s_calib);
    ShowToast(ok ? "电压增益已保存" : "保存失败!", 1200);
    Buzzer_BeepMs(60);

    char msg[96], s_g[16], s_r[16];
    fmt_fixed(s_g, sizeof(s_g), new_gain, 4);
    fmt_fixed(s_r, sizeof(s_r), s_cal_v_ref, 2);
    snprintf(msg, sizeof(msg), "[CAL] V_GAIN=%s (Ref=%sV, %s)\r\n", s_g, s_r, ok ? "SAVED" : "FAIL");
    UART_SendStr(msg);
}

static void DoCalib_ResZero(void)
{
    float raw = ADC_ReadChannelTrimmedMean(ADC_CHANNEL_1);
    if (raw >= (float)RES_OPEN_ADC_THRESH) {
        ShowToast("表笔开路!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    float denom = ADC_FULL_SCALE - raw;
    float r_raw = RES_REF_OHM * (raw / denom);
    if (r_raw > 100.0f) {
        ShowToast("未短接!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    s_calib.res_zero_ohm = r_raw;
    bool ok = Calib_Save(&s_calib);
    ShowToast(ok ? "电阻零点已保存" : "保存失败!", 1200);
    Buzzer_BeepMs(60);

    char msg[80], s_z[16];
    fmt_fixed(s_z, sizeof(s_z), r_raw, 2);
    snprintf(msg, sizeof(msg), "[CAL] R_ZERO=%s Ohm (%s)\r\n", s_z, ok ? "SAVED" : "FAIL");
    UART_SendStr(msg);
}

static void DoCalib_ResGain(void)
{
    float raw = ADC_ReadChannelTrimmedMean(ADC_CHANNEL_1);
    if (raw >= (float)RES_OPEN_ADC_THRESH || raw < 30.0f) {
        ShowToast("请检查表笔!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    float denom = ADC_FULL_SCALE - raw;
    float r_raw = RES_REF_OHM * (raw / denom);
    float r_net = r_raw - s_calib.res_zero_ohm;
    if (r_net < 10.0f) {
        ShowToast("阻值过小!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    float ref_ohm  = s_ref_res_table[s_cal_r_idx];
    float new_gain = ref_ohm / r_net;
    if (new_gain < 0.25f || new_gain > 4.0f) {
        ShowToast("超出范围!", 1200);
        Buzzer_BeepMs(150);
        return;
    }
    s_calib.res_gain = new_gain;
    bool ok = Calib_Save(&s_calib);
    ShowToast(ok ? "电阻增益已保存" : "保存失败!", 1200);
    Buzzer_BeepMs(60);

    char msg[96], s_g[16], s_r[16];
    fmt_fixed(s_g, sizeof(s_g), new_gain, 4);
    fmt_fixed(s_r, sizeof(s_r), ref_ohm, 0);
    snprintf(msg, sizeof(msg), "[CAL] R_GAIN=%s (Ref=%sOhm, %s)\r\n", s_g, s_r, ok ? "SAVED" : "FAIL");
    UART_SendStr(msg);
}

/* ============================================================================
 * 按键事件分发
 * ============================================================================ */
static void Handle_Keys(void)
{
    KeyEvent_t e_mode = Keys_PopEvent(KEY_ID_MODE);
    KeyEvent_t e_hold = Keys_PopEvent(KEY_ID_HOLD);
    KeyEvent_t e_up   = Keys_PopEvent(KEY_ID_UP);
    KeyEvent_t e_down = Keys_PopEvent(KEY_ID_DOWN);

    if (s_ui_page == UI_MEASURE) {
        if (e_mode == KEY_EVT_SHORT) {
            s_mode    = (MeterMode_t)((s_mode + 1U) % MODE_COUNT);
            s_is_hold = false;
            s_cont_beeping = false;
            Buzzer_SetContinuous(false);
            ResetMinMax();
            Buzzer_BeepMs(30);
        } else if (e_mode == KEY_EVT_LONG) {
            s_ui_page = UI_CAL_MENU;
            s_is_hold = false;
            Buzzer_SetContinuous(false);
            Buzzer_BeepMs(50);
        }

        if (e_hold == KEY_EVT_SHORT) {
            s_is_hold = !s_is_hold;
            if (s_is_hold) {
                s_disp_meas = s_live_meas;
            }
            Buzzer_BeepMs(30);
        } else if (e_hold == KEY_EVT_LONG) {
            ResetMinMax();
            ShowToast("极值已清零", 900);
            Buzzer_BeepMs(50);
        }

        /* 测量页下 KEY_UP 短按也可快速清零 MIN/MAX，KEY_DOWN 短按可立即串口发一帧 */
        if (e_up == KEY_EVT_SHORT) {
            ResetMinMax();
            ShowToast("极值已清零", 800);
            Buzzer_BeepMs(25);
        }
        if (e_down == KEY_EVT_SHORT) {
            Report_UART();
            ShowToast("串口已发送", 600);
            Buzzer_BeepMs(25);
        }
    } else if (s_ui_page == UI_CAL_MENU) {
        if (e_up == KEY_EVT_SHORT) {
            s_cal_cursor = (s_cal_cursor == 0U) ? 5U : (uint8_t)(s_cal_cursor - 1U);
            Buzzer_BeepMs(20);
        }
        if (e_down == KEY_EVT_SHORT) {
            s_cal_cursor = (uint8_t)((s_cal_cursor + 1U) % 6U);
            Buzzer_BeepMs(20);
        }
        if (e_mode == KEY_EVT_SHORT || e_mode == KEY_EVT_LONG) {
            s_ui_page = UI_MEASURE;
            Buzzer_BeepMs(30);
        }
        if (e_hold == KEY_EVT_SHORT) {
            switch (s_cal_cursor) {
                case 0: DoCalib_VoltZero(); break;
                case 1: s_ui_page = UI_CAL_V_GAIN; Buzzer_BeepMs(25); break;
                case 2: DoCalib_ResZero(); break;
                case 3: s_ui_page = UI_CAL_R_GAIN; Buzzer_BeepMs(25); break;
                case 4:
                    (void)Calib_ResetAndSave(&s_calib);
                    ShowToast("已恢复默认参数", 1200);
                    Buzzer_BeepMs(60);
                    UART_SendStr("[CAL] RESET TO DEFAULTS\r\n");
                    break;
                case 5:
                default:
                    s_ui_page = UI_MEASURE;
                    Buzzer_BeepMs(30);
                    break;
            }
        }
    } else if (s_ui_page == UI_CAL_V_GAIN) {
        if (e_up == KEY_EVT_SHORT) {
            s_cal_v_ref += 0.05f;
            if (s_cal_v_ref > 5.00f) s_cal_v_ref = 5.00f;
            Buzzer_BeepMs(15);
        } else if (e_up == KEY_EVT_LONG) {
            s_cal_v_ref += 0.50f;
            if (s_cal_v_ref > 5.00f) s_cal_v_ref = 5.00f;
            Buzzer_BeepMs(25);
        }
        if (e_down == KEY_EVT_SHORT) {
            s_cal_v_ref -= 0.05f;
            if (s_cal_v_ref < 0.50f) s_cal_v_ref = 0.50f;
            Buzzer_BeepMs(15);
        } else if (e_down == KEY_EVT_LONG) {
            s_cal_v_ref -= 0.50f;
            if (s_cal_v_ref < 0.50f) s_cal_v_ref = 0.50f;
            Buzzer_BeepMs(25);
        }
        if (e_hold == KEY_EVT_SHORT) {
            DoCalib_VoltGain();
            s_ui_page = UI_CAL_MENU;
        }
        if (e_mode == KEY_EVT_SHORT || e_mode == KEY_EVT_LONG) {
            s_ui_page = UI_CAL_MENU;
            Buzzer_BeepMs(25);
        }
    } else if (s_ui_page == UI_CAL_R_GAIN) {
        if (e_up == KEY_EVT_SHORT) {
            s_cal_r_idx = (uint8_t)((s_cal_r_idx + 1U) % REF_RES_COUNT);
            Buzzer_BeepMs(15);
        }
        if (e_down == KEY_EVT_SHORT) {
            s_cal_r_idx = (s_cal_r_idx == 0U) ? (uint8_t)(REF_RES_COUNT - 1U) : (uint8_t)(s_cal_r_idx - 1U);
            Buzzer_BeepMs(15);
        }
        if (e_hold == KEY_EVT_SHORT) {
            DoCalib_ResGain();
            s_ui_page = UI_CAL_MENU;
        }
        if (e_mode == KEY_EVT_SHORT || e_mode == KEY_EVT_LONG) {
            s_ui_page = UI_CAL_MENU;
            Buzzer_BeepMs(25);
        }
    }
}

/* ============================================================================
 * 对外生命周期接口
 * ============================================================================ */
void MeterApp_Init(void)
{
    /* 1. STM32F1 ADC 硬件自校准（显著减小片内零点偏移） */
    (void)HAL_ADCEx_Calibration_Start(&hadc1);

    /* 2. 初始化按键、蜂鸣器与 OLED */
    KeysBuzzer_Init();
    OLED_Init();

    /* 3. 从 Flash 加载校准参数 */
    bool loaded = Calib_Load(&s_calib);

    /* 4. 开机欢迎画面与串口启动信息 */
    OLED_Clear();
    OLED_DrawUTF8Centered(4,  "低压直流测量仪", false);
    OLED_DrawUTF8Centered(20, "0-5V / 100-10k\x7F", false);
    OLED_DrawUTF8Centered(34, loaded ? "校准: 已加载" : "校准: 默认", false);
    OLED_DrawUTF8Centered(48, "严禁测量市电!", false);
    OLED_Refresh();

    char boot_msg[160], s_vz[16], s_vg[16], s_rz[16], s_rg[16], s_div[16];
    fmt_fixed(s_vz,  sizeof(s_vz),  s_calib.volt_zero_adc, 1);
    fmt_fixed(s_vg,  sizeof(s_vg),  s_calib.volt_gain,     3);
    fmt_fixed(s_rz,  sizeof(s_rz),  s_calib.res_zero_ohm,  1);
    fmt_fixed(s_rg,  sizeof(s_rg),  s_calib.res_gain,      3);
    fmt_fixed(s_div, sizeof(s_div), VOLT_DIV_RATIO,        1);

    UART_SendStr("\r\n========================================\r\n");
    UART_SendStr("  STM32F103C8T6 Low-Voltage DC Meter\r\n");
    snprintf(boot_msg, sizeof(boot_msg),
             "  V_DIV=1/%s | R_REF=%dOhm | Calib=%s\r\n",
             s_div, (int)RES_REF_OHM, loaded ? "FLASH" : "DEFAULT");
    UART_SendStr(boot_msg);
    snprintf(boot_msg, sizeof(boot_msg),
             "  V_Z=%s V_G=%s | R_Z=%sOhm R_G=%s\r\n",
             s_vz, s_vg, s_rz, s_rg);
    UART_SendStr(boot_msg);
    UART_SendStr("========================================\r\n");

    Buzzer_BeepMs(50);
    HAL_Delay(50);
    Buzzer_Update();
    HAL_Delay(950);

    uint32_t now = HAL_GetTick();
    s_last_meas_ms = now;
    s_last_uart_ms = now;
    s_last_led_ms  = now;
}

void MeterApp_Loop(void)
{
    uint32_t now = HAL_GetTick();

    /* 1. 高频按键扫描与蜂鸣器状态更新 */
    Keys_Scan();
    Handle_Keys();
    Buzzer_Update();

    /* 2. 100ms 周期采样 + 刷新 OLED */
    if ((now - s_last_meas_ms) >= MEAS_PERIOD_MS) {
        s_last_meas_ms = now;
        Measure_CurrentMode();
        Render_OLED();
    }

    /* 3. 500ms 周期串口输出原始 ADC 与换算值 */
    if ((now - s_last_uart_ms) >= UART_REPORT_MS) {
        s_last_uart_ms = now;
        if (s_ui_page == UI_MEASURE) {
            Report_UART();
        }
    }

    /* 4. 500ms 心跳灯（PC13） */
    if ((now - s_last_led_ms) >= LED_BLINK_MS) {
        s_last_led_ms = now;
        HAL_GPIO_TogglePin(LED_RUN_GPIO_Port, LED_RUN_Pin);
    }
}
