#ifndef __OLED_SH1106_H
#define __OLED_SH1106_H

#include <stdint.h>
#include <stdbool.h>

#define OLED_WIDTH   128U
#define OLED_HEIGHT  64U
#define OLED_PAGES   8U

/* 自定义字符：在字符串中用 '\x7F' 显示欧姆符号 Ω */
#define OLED_CHAR_OHM  '\x7F'

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Refresh(void);
void OLED_DrawPixel(uint8_t x, uint8_t y, bool on);
void OLED_DrawHLine(uint8_t x, uint8_t y, uint8_t len, bool on);
void OLED_FillRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h, bool on);
void OLED_InvertRect(uint8_t x, uint8_t y, uint8_t w, uint8_t h);

/* 6x8 标准字体（每行最多 21 字符，共 8 行） */
void OLED_DrawChar6x8(uint8_t x, uint8_t y, char ch, bool invert);
void OLED_DrawStr6x8(uint8_t x, uint8_t y, const char *str, bool invert);

/* 12x16 放大粗体（基于 6x8 像素 2x 放大，适合主测量读数醒目显示） */
void OLED_DrawChar12x16(uint8_t x, uint8_t y, char ch);
void OLED_DrawStr12x16(uint8_t x, uint8_t y, const char *str);

/* UTF-8 中英文混排（汉字 12x12，ASCII 6x8 自动垂直居中对齐） */
uint8_t OLED_CalcUTF8Width(const char *str);
void OLED_DrawUTF8(uint8_t x, uint8_t y, const char *str, bool invert);
void OLED_DrawUTF8Centered(uint8_t y, const char *str, bool invert);

#endif /* __OLED_SH1106_H */
