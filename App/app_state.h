#ifndef __APP_STATE_H
#define __APP_STATE_H

#include "main.h"
#include "cmsis_os.h"
#include <stdint.h>

/* 任务间共享状态 */

/* 控制 -> 显示 / 通信：状态快照 */
extern volatile int32_t g_tgt;      /* 目标转速 */
extern volatile int32_t g_act;      /* 实际转速（编码器每 100ms 增量） */
extern volatile int32_t g_pwm;      /* 当前 PWM 比较值 */
extern volatile uint8_t g_run;      /* 1=运行 0=停止（EC11 按键或远程切换） */
extern volatile uint16_t g_ir;      /* 红外最新采样均值 */
extern volatile uint8_t g_alarm;    /* 1=遮挡报警 */

/* 控制 -> 人机：请求把当前参数写入 Flash */
extern volatile uint8_t g_save_req;
extern volatile int32_t g_save_tgt;
extern volatile uint32_t g_save_rt;
extern volatile uint8_t g_saved_flag;   /* 人机写完置 1，控制打印 */

/* 通信 -> 控制：远程命令队列元素（0=TGT 1=RUN） */
typedef struct
{
  uint8_t type;
  int32_t val;
} CmdMsg_t;
extern osMessageQueueId_t g_cmd_queue;

/* 创建命令队列并初始化串口打印互斥锁（在创建任务前调用） */
void App_Init(void);

#endif /* __APP_STATE_H */
