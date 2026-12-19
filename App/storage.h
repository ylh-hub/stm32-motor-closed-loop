#ifndef __STORAGE_H
#define __STORAGE_H

#include <stdint.h>

/* 掉电保存数据结构：目标转速 + 累计运行时间 + PID 参数 + 校验 */
typedef struct
{
  uint32_t magic;
  int32_t  target;
  uint32_t runtime_s;
  float    kp;
  float    ki;
  float    kd;
  uint32_t sum;
} SaveData_t;

/* 初始化 W25QXX 并读取上次保存的数据：
 *   返回 1 = 找到有效记录并填入 *d（打印 flash: found）
 *   返回 0 = 无记录或芯片初始化失败（打印对应提示） */
uint8_t Storage_Init(SaveData_t *d);

/* 保存目标转速与累计运行时间（PID 系数一并存档），返回 1 = 成功 */
uint8_t Storage_Save(int32_t target, uint32_t runtime_s);

#endif /* __STORAGE_H */
