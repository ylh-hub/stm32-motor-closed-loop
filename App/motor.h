#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

/* 电机模块初始化：TB6612 + 编码电机
 *   PB8 -> TIM4_CH3 (PWMA, 20kHz)    PA3 -> AIN1    PA2 -> AIN2
 *   PA0 -> TIM2_CH1 (编码器 A 相)    PA1 -> TIM2_CH2 (编码器 B 相)
 */
void Motor_Init(void);

/* 设置方向：forward!=0 时 AIN1=高/AIN2=低 */
void Motor_SetDirection(uint8_t forward);

/* 开环校准：60% 占空比跑 1.5s，返回每 100ms 编码器平均计数（未钳位） */
int32_t Motor_CalibrateBase(void);

/* 读取本次采样周期内的编码器增量（TIM2 16 位计数器差值） */
int16_t Motor_ReadDelta(void);

/* 设置 PWM 比较值（0~3599，占空比 = pwm / 3600） */
void Motor_SetPwm(int32_t pwm);

#endif /* __MOTOR_H */
