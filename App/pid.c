#include "pid.h"

void PID_Init(PID_t *pid, float kp, float ki, float kd)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->integral = 0;
  pid->prev_err = 0;
  pid->prev_pwm = 0;
}

/* 位置式 PID + 输出限幅 + 斜坡限幅；不使能时软停车 */
int32_t PID_Calc(PID_t *pid, int32_t target, int32_t actual, int32_t base, uint8_t enable)
{
  int32_t pwm;

  if (enable)
  {
    /* 归一化误差：实际 0 转时 e = +100；超速时 e 为负 */
    float e = (float)(target - actual) * 100.0f / (float)base;
    int32_t err_i = (int32_t)e;
    float pe, ie, de;

    pid->integral += err_i;
    if (pid->integral > 900) pid->integral = 900;
    if (pid->integral < -900) pid->integral = -900;
    pe = e - (float)pid->prev_err;
    pid->prev_err = err_i;
    ie = (float)pid->integral;
    de = pe;

    /* 位置式 PID（Kp=18, Ki=3, Kd=3） */
    pwm = (int32_t)(pid->kp * e + pid->ki * ie + pid->kd * de);
    /* 输出限幅到 2300（约 64%），满占空比冲击电流大会把 5V 电源拉垮 */
    if (pwm > 2300) pwm = 2300;
    if (pwm < 0)    pwm = 0;
    /* 斜坡限幅：每 100ms 最多变化 ±150，软启动、防电流冲击 */
    if (pwm > pid->prev_pwm + 150) pwm = pid->prev_pwm + 150;
    if (pwm < pid->prev_pwm - 150) pwm = pid->prev_pwm - 150;
  }
  else
  {
    /* 停止 / 遮挡：软停车，每 100ms 降 150；清积分，恢复时不冲 */
    pwm = pid->prev_pwm - 150;
    if (pwm < 0) pwm = 0;
    pid->integral = 0;
    pid->prev_err = 0;
  }
  pid->prev_pwm = pwm;
  return pwm;
}
