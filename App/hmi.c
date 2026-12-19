#include "hmi.h"
#include "app_state.h"
#include "ec11.h"
#include "display.h"
#include "storage.h"

static void StartTaskLed(void *argument);

static const osThreadAttr_t s_taskLedAttr = {
  .name = "taskLed",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};

void TaskLed_Create(void)
{
  (void)osThreadNew(StartTaskLed, NULL, &s_taskLedAttr);
}

/* 人机任务：10ms 扫按键、收到请求时写 Flash、每 250ms 刷一次 OLED 与状态灯 */
void StartTaskLed(void *argument)
{
  uint8_t tick = 0;

  Display_Init();

  for(;;)
  {
    /* ---- 10ms 扫描一次 EC11 按键：按下瞬间切换 运行/停止 ---- */
    if (EC11_ButtonScan10ms())
    {
      g_run = (uint8_t)(!g_run);
    }

    /* ---- 收到保存请求：写 W25Q（不占用 PID 的 100ms 节拍） ---- */
    if (g_save_req)
    {
      g_save_req = 0;
      if (Storage_Save(g_save_tgt, g_save_rt)) g_saved_flag = 1;
    }

    tick++;
    if (tick >= 25)   /* 每 250ms 刷一次 OLED + 状态灯 */
    {
      tick = 0;
      Display_Refresh();
    }

    osDelay(10);
  }
}
