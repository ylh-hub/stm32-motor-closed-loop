#include "storage.h"
#include "W25Qxx.h"
#include "app_uart.h"

#define SAVE_MAGIC 0x5A5AA5A5u
#define SAVE_ADDR  0x000000u    /* 第 0 扇区（4KB 对齐） */

static uint32_t Save_Sum(const uint8_t *p, int n)
{
  uint32_t sm = 0;
  int k;
  for (k = 0; k < n; k++) sm += p[k];
  return sm;
}

/* 从 Flash 读取并校验（不打印） */
static uint8_t Flash_Load(SaveData_t *d)
{
  W25QXX_ReadBytes(SAVE_ADDR, (uint8_t *)d, sizeof(SaveData_t));
  if (d->magic != SAVE_MAGIC) return 0;
  if (d->sum != Save_Sum((uint8_t *)d, sizeof(SaveData_t) - 4)) return 0;
  return 1;
}

/* 写入 Flash（补魔数与校验和） */
static uint8_t Flash_Save(const SaveData_t *d)
{
  SaveData_t t = *d;
  t.magic = SAVE_MAGIC;
  t.sum = 0;
  t.sum = Save_Sum((uint8_t *)&t, sizeof(SaveData_t) - 4);
  return (W25QXX_WriteBytes(SAVE_ADDR, (uint8_t *)&t, sizeof(SaveData_t)) > 0) ? 1 : 0;
}

uint8_t Storage_Init(SaveData_t *d)
{
  if (W25QXX_Init())
  {
    if (Flash_Load(d))
    {
      app_printf("flash: found tgt=%ld rt=%lu s\r\n", (long)d->target, (unsigned long)d->runtime_s);
      return 1;
    }
    app_printf("flash: empty\r\n");
    return 0;
  }
  app_printf("flash: W25Q128 init fail\r\n");
  return 0;
}

uint8_t Storage_Save(int32_t target, uint32_t runtime_s)
{
  SaveData_t t;
  t.target = target;
  t.runtime_s = runtime_s;
  t.kp = 18.0f;
  t.ki = 3.0f;
  t.kd = 3.0f;
  return Flash_Save(&t);
}
