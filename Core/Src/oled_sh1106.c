#include "oled_sh1106.h"
#include "oled_font_cn12.h"
#include "meter_config.h"
#include "main.h"
#include "spi.h"
#include <string.h>

static uint8_t s_gram[OLED_PAGES][OLED_WIDTH];

/* 标准 5x7 ASCII 字库（字符 0x20 ' ' ~ 0x7E '~'，以及 0x7F 自定义欧姆符 'Ω'）
 * 每列 1 字节，低位在上（bit0 = y+0, bit7 = y+7） */
static const uint8_t FONT5X7[96][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* 0x20 ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* 0x21 '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* 0x22 '"' */
    {0x14,0x7F,0x14,0x7F,0x14}, /* 0x23 '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* 0x24 '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* 0x25 '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* 0x26 '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* 0x27 ''' */
    {0x00,0x1C,0x22,0x41,0x00}, /* 0x28 '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* 0x29 ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* 0x2A '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* 0x2B '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* 0x2C ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* 0x2D '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* 0x2E '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* 0x2F '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0x30 '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* 0x31 '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* 0x32 '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* 0x33 '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* 0x34 '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* 0x35 '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 0x36 '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* 0x37 '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* 0x38 '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* 0x39 '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* 0x3A ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* 0x3B ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* 0x3C '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* 0x3D '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* 0x3E '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* 0x3F '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* 0x40 '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 0x41 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 0x42 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 0x43 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 0x44 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 0x45 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 0x46 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 0x47 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 0x48 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 0x49 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 0x4A 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 0x4B 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 0x4C 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 0x4D 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 0x4E 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 0x4F 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 0x50 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 0x51 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 0x52 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 0x53 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 0x54 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 0x55 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 0x56 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 0x57 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 0x58 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 0x59 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 0x5A 'Z' */
    {0x00,0x7F,0x41,0x41,0x00}, /* 0x5B '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* 0x5C '\' */
    {0x00,0x41,0x41,0x7F,0x00}, /* 0x5D ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* 0x5E '^' */
    {0x40,0x40,0x40,0x40,0x40}, /* 0x5F '_' */
    {0x00,0x01,0x02,0x04,0x00}, /* 0x60 '`' */
    {0x20,0x54,0x54,0x54,0x78}, /* 0x61 'a' */
    {0x7F,0x48,0x44,0x44,0x38}, /* 0x62 'b' */
    {0x38,0x44,0x44,0x44,0x20}, /* 0x63 'c' */
    {0x38,0x44,0x44,0x48,0x7F}, /* 0x64 'd' */
    {0x38,0x54,0x54,0x54,0x18}, /* 0x65 'e' */
    {0x08,0x7E,0x09,0x01,0x02}, /* 0x66 'f' */
    {0x0C,0x52,0x52,0x52,0x3E}, /* 0x67 'g' */
    {0x7F,0x08,0x04,0x04,0x78}, /* 0x68 'h' */
    {0x00,0x44,0x7D,0x40,0x00}, /* 0x69 'i' */
    {0x20,0x40,0x44,0x3D,0x00}, /* 0x6A 'j' */
    {0x7F,0x10,0x28,0x44,0x00}, /* 0x6B 'k' */
    {0x00,0x41,0x7F,0x40,0x00}, /* 0x6C 'l' */
    {0x7C,0x04,0x18,0x04,0x78}, /* 0x6D 'm' */
    {0x7C,0x08,0x04,0x04,0x78}, /* 0x6E 'n' */
    {0x38,0x44,0x44,0x44,0x38}, /* 0x6F 'o' */
    {0x7C,0x14,0x14,0x14,0x08}, /* 0x70 'p' */
    {0x08,0x14,0x14,0x18,0x7C}, /* 0x71 'q' */
    {0x7C,0x08,0x04,0x04,0x08}, /* 0x72 'r' */
    {0x48,0x54,0x54,0x54,0x20}, /* 0x73 's' */
    {0x04,0x3F,0x44,0x40,0x20}, /* 0x74 't' */
    {0x3C,0x40,0x40,0x20,0x7C}, /* 0x75 'u' */
    {0x1C,0x20,0x40,0x20,0x1C}, /* 0x76 'v' */
    {0x3C,0x40,0x30,0x40,0x3C}, /* 0x77 'w' */
    {0x44,0x28,0x10,0x28,0x44}, /* 0x78 'x' */
    {0x0C,0x50,0x50,0x50,0x3C}, /* 0x79 'y' */
    {0x44,0x64,0x54,0x4C,0x44}, /* 0x7A 'z' */
    {0x00,0x08,0x36,0x41,0x00}, /* 0x7B '{' */
    {0x00,0x00,0x7F,0x00,0x00}, /* 0x7C '|' */
    {0x00,0x41,0x36,0x08,0x00}, /* 0x7D '}' */
    {0x10,0x08,0x08,0x10,0x08}, /* 0x7E '~' */
    {0x5C,0x62,0x01,0x62,0x5C}  /* 0x7F 'Ω' (Ohm) */
};

static inline void OLED_CS_Low(void)  { HAL_GPIO_WritePin(OLED_CS_GPIO_Port, OLED_CS_Pin, GPIO_PIN_RESET); }
static inline void OLED_CS_High(void) { HAL_GPIO_WritePin(OLED_CS_GPIO_Port, OLED_CS_Pin, GPIO_PIN_SET); }
static inline void OLED_DC_Cmd(void)  { HAL_GPIO_WritePin(OLED_DC_GPIO_Port, OLED_DC_Pin, GPIO_PIN_RESET); }
static inline void OLED_DC_Data(void) { HAL_GPIO_WritePin(OLED_DC_GPIO_Port, OLED_DC_Pin, GPIO_PIN_SET); }
static inline void OLED_RES_Low(void) { HAL_GPIO_WritePin(OLED_RES_GPIO_Port, OLED_RES_Pin, GPIO_PIN_RESET); }
static inline void OLED_RES_High(void){ HAL_GPIO_WritePin(OLED_RES_GPIO_Port, OLED_RES_Pin, GPIO_PIN_SET); }

static void OLED_WriteCmd(uint8_t cmd)
{
    OLED_DC_Cmd();
    OLED_CS_Low();
    (void)HAL_SPI_Transmit(&hspi1, &cmd, 1, 20);
    OLED_CS_High();
}

static void OLED_WriteDataBuf(const uint8_t *buf, uint16_t len)
{
    OLED_DC_Data();
    OLED_CS_Low();
    (void)HAL_SPI_Transmit(&hspi1, (uint8_t *)buf, len, 50);
    OLED_CS_High();
}

void OLED_Init(void)
{
    /* 预先使能 SPI1，避免首次拉低 CS 后时钟线出现毛刺 */
    __HAL_SPI_ENABLE(&hspi1);

    /* 硬件复位 */
    OLED_CS_High();
    OLED_DC_Cmd();
    OLED_RES_Low();
    HAL_Delay(50);
    OLED_RES_High();
    HAL_Delay(100);

    /* 兼容 SH1106 与 SSD1306/SSD1315 的 128x64 初始化序列 */
    static const uint8_t init_cmds[] = {
        0xAE,       /* 关闭显示 */
        0x02,       /* 低列地址 */
        0x10,       /* 高列地址 */
        0x40,       /* 起始行 0 */
        0xB0,       /* 页地址 0 */
        0x81, 0xCF, /* 对比度设置 */
        0xA1,       /* 列映射正常（左到右） */
        0xA6,       /* 正常显示（非反色） */
        0xA8, 0x3F, /* 复用率 1/64 */
        0xAD, 0x8B, /* SH1106 内部 DC-DC 升压开启 */
        0x32,       /* SH1106 电荷泵电压 8.0V */
        0x8D, 0x14, /* SSD1306/SSD1315 内部电荷泵开启（SH1106 自动忽略） */
        0xC8,       /* 行扫描正常（上到下） */
        0xD3, 0x00, /* 显示偏移 0 */
        0xD5, 0x80, /* 时钟分频与晶振频率 */
        0xD9, 0x22, /* 预充电周期 */
        0xDA, 0x12, /* COM 引脚硬件配置 */
        0xDB, 0x35, /* VCOMH 电平 */
        0xA4,       /* 正常按 RAM 显示 */
        0xAF        /* 开启显示 */
    };

    for (uint32_t i = 0; i < sizeof(init_cmds); i++) {
        OLED_WriteCmd(init_cmds[i]);
    }

    OLED_Clear();
    OLED_Refresh();
}

void OLED_Clear(void)
{
    memset(s_gram, 0, sizeof(s_gram));
}

void OLED_Refresh(void)
{
    uint8_t col_low  = (uint8_t)(0x00U | (OLED_COL_OFFSET & 0x0FU));
    uint8_t col_high = (uint8_t)(0x10U | ((OLED_COL_OFFSET >> 4) & 0x0FU));

    for (uint8_t page = 0; page < OLED_PAGES; page++) {
        OLED_WriteCmd((uint8_t)(0xB0U + page));
        OLED_WriteCmd(col_low);
        OLED_WriteCmd(col_high);
        OLED_WriteDataBuf(s_gram[page], OLED_WIDTH);
    }
}

void OLED_DrawPixel(uint8_t x, uint8_t y, bool on)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) {
        return;
    }
    uint8_t page = y >> 3;
    uint8_t mask = (uint8_t)(1U << (y & 7U));
    if (on) {
        s_gram[page][x] |= mask;
    } else {
        s_gram[page][x] &= (uint8_t)(~mask);
    }
}

void OLED_DrawHLine(uint8_t x, uint8_t y, uint8_t len, bool on)
{
    for (uint8_t i = 0; i < len; i++) {
        OLED_DrawPixel((uint8_t)(x + i), y, on);
    }
}

void OLED_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, bool on)
{
    for (uint8_t dy = 0; dy < h; dy++) {
        for (uint8_t dx = 0; dx < w; dx++) {
            OLED_DrawPixel((uint8_t)(x + dx), (uint8_t)(y + dy), on);
        }
    }
}

void OLED_InvertRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
    for (uint8_t dy = 0; dy < h; dy++) {
        uint8_t py = (uint8_t)(y + dy);
        if (py >= OLED_HEIGHT) break;
        uint8_t page = py >> 3;
        uint8_t mask = (uint8_t)(1U << (py & 7U));
        for (uint8_t dx = 0; dx < w; dx++) {
            uint8_t px = (uint8_t)(x + dx);
            if (px >= OLED_WIDTH) break;
            s_gram[page][px] ^= mask;
        }
    }
}

void OLED_DrawChar6x8(uint8_t x, uint8_t y, char ch, bool invert)
{
    uint8_t idx = ((uint8_t)ch >= 0x20U && (uint8_t)ch <= 0x7FU) ? (uint8_t)((uint8_t)ch - 0x20U) : 0U;
    const uint8_t *glyph = FONT5X7[idx];

    for (uint8_t col = 0; col < 6U; col++) {
        uint8_t bits = (col < 5U) ? glyph[col] : 0x00U;
        for (uint8_t row = 0; row < 8U; row++) {
            bool pix = ((bits >> row) & 0x01U) != 0U;
            if (invert) pix = !pix;
            OLED_DrawPixel((uint8_t)(x + col), (uint8_t)(y + row), pix);
        }
    }
}

void OLED_DrawStr6x8(uint8_t x, uint8_t y, const char *str, bool invert)
{
    uint8_t cx = x;
    while (*str != '\0' && cx + 6U <= OLED_WIDTH) {
        OLED_DrawChar6x8(cx, y, *str++, invert);
        cx = (uint8_t)(cx + 6U);
    }
}

void OLED_DrawChar12x16(uint8_t x, uint8_t y, char ch)
{
    uint8_t idx = ((uint8_t)ch >= 0x20U && (uint8_t)ch <= 0x7FU) ? (uint8_t)((uint8_t)ch - 0x20U) : 0U;
    const uint8_t *glyph = FONT5X7[idx];

    for (uint8_t col = 0; col < 5U; col++) {
        uint8_t bits = glyph[col];
        for (uint8_t row = 0; row < 7U; row++) {
            bool pix = ((bits >> row) & 0x01U) != 0U;
            if (pix) {
                uint8_t px = (uint8_t)(x + col * 2U);
                uint8_t py = (uint8_t)(y + row * 2U);
                OLED_DrawPixel(px, py, true);
                OLED_DrawPixel((uint8_t)(px + 1U), py, true);
                OLED_DrawPixel(px, (uint8_t)(py + 1U), true);
                OLED_DrawPixel((uint8_t)(px + 1U), (uint8_t)(py + 1U), true);
            }
        }
    }
}

void OLED_DrawStr12x16(uint8_t x, uint8_t y, const char *str)
{
    uint8_t cx = x;
    while (*str != '\0' && cx + 11U <= OLED_WIDTH) {
        OLED_DrawChar12x16(cx, y, *str++);
        cx = (uint8_t)(cx + 12U);
    }
}

static const OledFontCn12_t *OLED_FindCn12(const uint8_t *utf8)
{
    for (uint32_t i = 0; i < OLED_FONT_CN12_COUNT; i++) {
        if (OLED_FONT_CN12[i].utf8[0] == utf8[0] &&
            OLED_FONT_CN12[i].utf8[1] == utf8[1] &&
            OLED_FONT_CN12[i].utf8[2] == utf8[2]) {
            return &OLED_FONT_CN12[i];
        }
    }
    return NULL;
}

static void OLED_DrawCn12(uint8_t x, uint8_t y, const OledFontCn12_t *glyph, bool invert)
{
    for (uint8_t row = 0; row < 12U; row++) {
        uint16_t bits = glyph->rows[row];
        for (uint8_t col = 0; col < 12U; col++) {
            bool pix = ((bits >> (11U - col)) & 0x01U) != 0U;
            if (invert) pix = !pix;
            OLED_DrawPixel((uint8_t)(x + col), (uint8_t)(y + row), pix);
        }
    }
}

uint8_t OLED_CalcUTF8Width(const char *str)
{
    uint16_t w = 0U;
    const uint8_t *p = (const uint8_t *)str;
    while (*p != '\0') {
        if ((*p & 0xF0U) == 0xE0U && p[1] != '\0' && p[2] != '\0') {
            w += 12U;
            p += 3;
        } else {
            w += 6U;
            p += 1;
        }
    }
    return (w > 255U) ? 255U : (uint8_t)w;
}

void OLED_DrawUTF8(uint8_t x, uint8_t y, const char *str, bool invert)
{
    uint8_t cx = x;
    const uint8_t *p = (const uint8_t *)str;
    while (*p != '\0') {
        if ((*p & 0xF0U) == 0xE0U && p[1] != '\0' && p[2] != '\0') {
            if (cx + 12U > OLED_WIDTH) break;
            const OledFontCn12_t *g = OLED_FindCn12(p);
            if (g != NULL) {
                OLED_DrawCn12(cx, y, g, invert);
            } else {
                OLED_DrawChar6x8(cx, (uint8_t)(y + 2U), '?', invert);
            }
            cx = (uint8_t)(cx + 12U);
            p += 3;
        } else {
            if (cx + 6U > OLED_WIDTH) break;
            if (invert) {
                OLED_FillRect(cx, y, 6U, 12U, true);
            }
            OLED_DrawChar6x8(cx, (uint8_t)(y + 2U), (char)(*p), invert);
            cx = (uint8_t)(cx + 6U);
            p += 1;
        }
    }
}

void OLED_DrawUTF8Centered(uint8_t y, const char *str, bool invert)
{
    uint8_t w = OLED_CalcUTF8Width(str);
    uint8_t x = (w < OLED_WIDTH) ? (uint8_t)((OLED_WIDTH - w) / 2U) : 0U;
    OLED_DrawUTF8(x, y, str, invert);
}
