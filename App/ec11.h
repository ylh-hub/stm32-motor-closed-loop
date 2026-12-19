#ifndef __EC11_H
#define __EC11_H

#include <stdint.h>

/* EC11 旋钮初始化
 *   S1 -> PA6 (TIM3_CH1)   S2 -> PA7 (TIM3_CH2)   编码器硬件 4 倍频
 *   KEY -> PB0 (GPIO 输入上拉，按下为低)
 */
void EC11_Init(void);

/* 读取旋钮增量并更新目标：每转一格（4 个计数）目标 ±8，范围 40 ~ base */
int32_t EC11_UpdateTarget(int32_t target, int32_t base);

/* 按键扫描（每 10ms 调用一次）：30ms 消抖，检测到按下瞬间返回 1 */
uint8_t EC11_ButtonScan10ms(void);

#endif /* __EC11_H */
