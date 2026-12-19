#include "display.h"
#include "main.h"
#include "OLED.h"
#include "app_state.h"

void Display_Init(void)
{
  OLED_Init();
  OLED_Clear();
  OLED_Update();
}

/* 刷新 OLED 与状态灯（由显示任务每 250ms 调用一次） */
void Display_Refresh(void)
{
  int32_t t, a, p, r;
  uint8_t w = 0;
  const char *st;

  t = g_tgt;
  a = g_act;
  p = g_pwm;
  if (t > 0)
  {
    r = a * 100 / t;          /* 实际/目标 的百分比 */
    if (r < 0)   r = 0;
    if (r > 100) r = 100;
    w = (uint8_t)(r * 120 / 100);
  }
  if (g_alarm)      st = "ALRM";
  else if (g_run)   st = "RUN";
  else              st = "STOP";
  OLED_Printf(0, 0,  OLED_8X16, "TGT:%4ld %s", (long)t, st);
  OLED_Printf(0, 16, OLED_8X16, "ACT:%4ld", (long)a);
  OLED_Printf(0, 32, OLED_8X16, "PWM:%4ld", (long)p);
  OLED_DrawRectangle(0, 50, 124, 12, OLED_UNFILLED);
  if (w > 0) OLED_DrawRectangle(2, 52, w, 8, OLED_FILLED);
  OLED_ClearArea((uint8_t)(2 + w), 52, (uint8_t)(120 - w), 8);
  OLED_Update();

  /* LED1 运行指示：亮 = 运行，灭 = 停止（低电平点亮） */
  if (g_run) HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
  else       HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_SET);

  /* LED2 报警灯：遮挡时闪烁，平时灭 */
  if (g_alarm) HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_3);
  else         HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
}
