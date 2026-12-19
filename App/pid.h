#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/* 速度环位置式 PID 状态 */
typedef struct
{
  float kp, ki, kd;   /* 增益 */
  int32_t integral;   /* 积分累计（限幅 ±900） */
  int32_t prev_err;   /* 上一拍误差（取整后） */
  int32_t prev_pwm;   /* 上一拍输出（用于斜坡限幅与软停车） */
} PID_t;

/* 初始化 PID 参数 */
void PID_Init(PID_t *pid, float kp, float ki, float kd);

/* 执行一次 PID 计算并返回新的 PWM 值（0~2300，每拍变化 ±150）
 * enable=1 正常闭环；enable=0 软停车（清积分，每拍降 150）
 */
int32_t PID_Calc(PID_t *pid, int32_t target, int32_t actual, int32_t base, uint8_t enable);

#endif /* __PID_H */
