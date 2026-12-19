#include "motor.h"
#include "main.h"
#include "cmsis_os.h"

static TIM_HandleTypeDef s_htim2;    /* TIM2 编码器模式：PA0=CH1, PA1=CH2（电机测速） */
static TIM_HandleTypeDef s_htim4;    /* TIM4 PWM：PB8=CH3，20kHz 驱动 TB6612 PWMA */
static int16_t s_last_cnt = 0;       /* 上次编码器计数值，算增量用 */

/* 电机模块初始化：TB6612 + 编码电机 */
void Motor_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_Encoder_InitTypeDef sEncoder = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();

  /* 方向脚 PA2 / PA3：推挽输出 */
  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* 编码器输入 PA0 / PA1：输入上拉 */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* PWM 输出 PB8：复用推挽 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* TIM4_CH3: 72MHz / (0+1) / (3599+1) = 20kHz */
  s_htim4.Instance = TIM4;
  s_htim4.Init.Prescaler = 0;
  s_htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  s_htim4.Init.Period = 3599;
  s_htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  s_htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  HAL_TIM_PWM_Init(&s_htim4);

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&s_htim4, &sConfigOC, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&s_htim4, TIM_CHANNEL_3);

  /* TIM2: 编码器模式 TI1+TI2 双边沿（4 倍频） */
  s_htim2.Instance = TIM2;
  s_htim2.Init.Prescaler = 0;
  s_htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  s_htim2.Init.Period = 65535;
  s_htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  s_htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sEncoder.EncoderMode = TIM_ENCODERMODE_TI12;
  sEncoder.IC1Polarity = TIM_ICPOLARITY_RISING;
  sEncoder.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sEncoder.IC1Prescaler = TIM_ICPSC_DIV1;
  sEncoder.IC1Filter = 6;
  sEncoder.IC2Polarity = TIM_ICPOLARITY_RISING;
  sEncoder.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sEncoder.IC2Prescaler = TIM_ICPSC_DIV1;
  sEncoder.IC2Filter = 6;
  HAL_TIM_Encoder_Init(&s_htim2, &sEncoder);
  HAL_TIM_Encoder_Start(&s_htim2, TIM_CHANNEL_ALL);

  s_last_cnt = (int16_t)__HAL_TIM_GET_COUNTER(&s_htim2);
}

/* 设置方向：forward!=0 时 AIN1(PA3)=高、AIN2(PA2)=低 */
void Motor_SetDirection(uint8_t forward)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, forward ? GPIO_PIN_SET : GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, forward ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/* 开环校准：60% 占空比（2160/3600）跑 1.5 秒，测出基准速度（每 100ms 编码器计数） */
int32_t Motor_CalibrateBase(void)
{
  int32_t acc = 0;
  int i;
  int16_t now_cnt;

  s_last_cnt = (int16_t)__HAL_TIM_GET_COUNTER(&s_htim2);
  Motor_SetPwm(2160);
  for (i = 0; i < 15; i++)
  {
    osDelay(100);
    now_cnt = (int16_t)__HAL_TIM_GET_COUNTER(&s_htim2);
    acc += (int16_t)(now_cnt - s_last_cnt);
    s_last_cnt = now_cnt;
  }
  Motor_SetPwm(0);
  return acc / 15;
}

/* 读取本次采样周期内的编码器增量 */
int16_t Motor_ReadDelta(void)
{
  int16_t now_cnt = (int16_t)__HAL_TIM_GET_COUNTER(&s_htim2);
  int16_t delta = (int16_t)(now_cnt - s_last_cnt);
  s_last_cnt = now_cnt;
  return delta;
}

/* 设置 PWM 比较值 */
void Motor_SetPwm(int32_t pwm)
{
  __HAL_TIM_SET_COMPARE(&s_htim4, TIM_CHANNEL_3, (uint16_t)pwm);
}
