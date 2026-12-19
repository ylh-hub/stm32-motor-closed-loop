#include "ir_sensor.h"
#include "main.h"
#include "app_state.h"

static ADC_HandleTypeDef s_hadc1;       /* ADC1：PB1 = IN9（红外模拟量） */
static DMA_HandleTypeDef s_hdma_adc1;   /* DMA1_Channel1：ADC1 循环搬运 */
static volatile uint16_t s_adc_buf[16]; /* DMA 采样缓冲（16 点均值） */

void IR_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  ADC_ChannelConfTypeDef sConfig = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* ADC 时钟 = PCLK2/6 = 12MHz（规格要求 <= 14MHz） */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);

  /* PB1：模拟输入 */
  GPIO_InitStruct.Pin = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* PA8 蜂鸣器：推挽输出，默认低（不响） */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  /* PB3 LED2 报警灯：推挽输出，默认高（灭） */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);

  /* DMA1_Channel1：ADC1 -> s_adc_buf，循环模式 */
  s_hdma_adc1.Instance = DMA1_Channel1;
  s_hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
  s_hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
  s_hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
  s_hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  s_hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  s_hdma_adc1.Init.Mode = DMA_CIRCULAR;
  s_hdma_adc1.Init.Priority = DMA_PRIORITY_LOW;
  HAL_DMA_Init(&s_hdma_adc1);
  __HAL_LINKDMA(&s_hadc1, DMA_Handle, s_hdma_adc1);

  /* ADC1：单通道、连续转换 */
  s_hadc1.Instance = ADC1;
  s_hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  s_hadc1.Init.ContinuousConvMode = ENABLE;
  s_hadc1.Init.DiscontinuousConvMode = DISABLE;
  s_hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  s_hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  s_hadc1.Init.NbrOfConversion = 1;
  HAL_ADC_Init(&s_hadc1);

  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  HAL_ADC_ConfigChannel(&s_hadc1, &sConfig);

  HAL_ADC_Start_DMA(&s_hadc1, (uint32_t *)s_adc_buf, 16);
}

/* 16 点均值并刷新 g_ir */
uint32_t IR_ReadAverage(void)
{
  uint32_t ir_sum = 0;
  uint32_t ir;
  int i;

  for (i = 0; i < 16; i++) ir_sum += s_adc_buf[i];
  ir = ir_sum / 16;
  g_ir = (uint16_t)ir;
  return ir;
}

/* 遮挡判定：偏离基准 > 600 判为遮挡，连续 3 拍确认；驱动蜂鸣器并更新 g_alarm */
uint8_t IR_UpdateAlarm(uint32_t ir, uint32_t ir_base)
{
  static uint8_t block_cnt = 0;
  uint8_t alarm;
  uint32_t dv;

  dv = (ir > ir_base) ? (ir - ir_base) : (ir_base - ir);
  if (dv > 600)
  {
    if (block_cnt < 6) block_cnt++;
  }
  else
  {
    if (block_cnt > 0) block_cnt--;
  }
  alarm = (block_cnt >= 3) ? 1 : 0;
  g_alarm = alarm;
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, alarm ? GPIO_PIN_SET : GPIO_PIN_RESET);  /* 蜂鸣器 */
  return alarm;
}
