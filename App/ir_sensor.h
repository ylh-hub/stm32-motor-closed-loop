#ifndef __IR_SENSOR_H
#define __IR_SENSOR_H

#include <stdint.h>

/* 红外遮挡采样 + 报警输出初始化
 *   PB1 -> ADC1_IN9（U14 座 AO 针，DMA1_Ch1 循环搬运 16 点）
 *   PA8 -> 蜂鸣器（高电平响，需插 BEEP 跳线帽 H11）
 *   PB3 -> LED2 报警灯（低电平点亮）
 */
void IR_Init(void);

/* 读取 16 点 DMA 均值（12 位 ADC），同时刷新 g_ir */
uint32_t IR_ReadAverage(void);

/* 遮挡判定：偏离基准 > 600 连续 3 拍判报警；更新 g_alarm 并驱动蜂鸣器 */
uint8_t IR_UpdateAlarm(uint32_t ir, uint32_t ir_base);

#endif /* __IR_SENSOR_H */
