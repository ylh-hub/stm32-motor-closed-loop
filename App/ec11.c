#include "ec11.h"
#include "main.h"

static TIM_HandleTypeDef s_htim3;    /* TIM3 编码器模式：PA6=CH1(EC11 S1), PA7=CH2(EC11 S2) */
static int16_t s_ec11_last = 0;      /* 上次计数值，算增量用 */
static int32_t s_knob_acc = 0;       /* 旋钮增量的余数累加 */

void EC11_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  TIM_Encoder_InitTypeDef sEncoder = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();

  /* PA6 / PA7：输入上拉（模块自带 10k 上拉，内部上拉双保险） */
  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PB0：EC11 按键 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  s_htim3.Instance = TIM3;
  s_htim3.Init.Prescaler = 0;
  s_htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  s_htim3.Init.Period = 65535;
  s_htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  s_htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sEncoder.EncoderMode = TIM_ENCODERMODE_TI12;
  sEncoder.IC1Polarity = TIM_ICPOLARITY_RISING;
  sEncoder.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sEncoder.IC1Prescaler = TIM_ICPSC_DIV1;
  sEncoder.IC1Filter = 6;
  sEncoder.IC2Polarity = TIM_ICPOLARITY_RISING;
  sEncoder.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sEncoder.IC2Prescaler = TIM_ICPSC_DIV1;
  sEncoder.IC2Filter = 6;
  HAL_TIM_Encoder_Init(&s_htim3, &sEncoder);
  HAL_TIM_Encoder_Start(&s_htim3, TIM_CHANNEL_ALL);

  s_ec11_last = (int16_t)__HAL_TIM_GET_COUNTER(&s_htim3);
}

/* 读取旋钮增量（每 100ms 调一次）：转一格(4 个计数) 目标 ±8 */
int32_t EC11_UpdateTarget(int32_t target, int32_t base)
{
  int16_t now_ec = (int16_t)__HAL_TIM_GET_COUNTER(&s_htim3);
  int16_t edelta = (int16_t)(now_ec - s_ec11_last);
  s_ec11_last = now_ec;

  if (edelta != 0)
  {
    s_knob_acc += edelta;
    while (s_knob_acc >= 4)
    {
      s_knob_acc -= 4;
      target += 8;
      if (target > base) target = base;
    }
    while (s_knob_acc <= -4)
    {
      s_knob_acc += 4;
      target -= 8;
      if (target < 40) target = 40;
    }
  }
  return target;
}

/* 按键扫描：30ms 消抖，按下瞬间返回 1 */
uint8_t EC11_ButtonScan10ms(void)
{
  static uint8_t last_raw = 1, stable = 1, dbc = 0;
  uint8_t raw = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_RESET) ? 0 : 1;

  if (raw == last_raw)
  {
    if (dbc < 3) dbc++;
  }
  else
  {
    last_raw = raw;
    dbc = 0;
  }
  if (dbc >= 3 && stable != last_raw)
  {
    stable = last_raw;
    if (stable == 0) return 1;
  }
  return 0;
}
