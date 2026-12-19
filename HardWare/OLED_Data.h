#ifndef __OLED_DATA_H
#define __OLED_DATA_H

#include <stdint.h>

/* 汉字编码宽度：GB2312为2字节，UTF-8为3字节 */
#define OLED_CHN_CHAR_WIDTH    2

/* 汉字字模单元 */
typedef struct
{
    char Index[OLED_CHN_CHAR_WIDTH + 1];  /* 汉字索引 */
    uint8_t Data[32];                     /* 16x16点阵数据 */
} ChineseCell_t;

/* ASCII 字模（8x16 / 6x8） */
extern const uint8_t OLED_F8x16[][16];
extern const uint8_t OLED_F6x8[][6];

/* 汉字字模表 */
extern const ChineseCell_t OLED_CF16x16[];

/* 图片资源（二极管图标，16x16） */
extern const uint8_t Diode[];

#endif
