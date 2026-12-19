#include "app_state.h"
#include "app_uart.h"

/* 共享状态定义 */
volatile int32_t g_tgt = 0, g_act = 0, g_pwm = 0;
volatile uint8_t g_run = 1;
volatile uint16_t g_ir = 0;
volatile uint8_t g_alarm = 0;
volatile uint8_t g_save_req = 0;
volatile int32_t g_save_tgt = 0;
volatile uint32_t g_save_rt = 0;
volatile uint8_t g_saved_flag = 0;

osMessageQueueId_t g_cmd_queue = NULL;

void App_Init(void)
{
  g_cmd_queue = osMessageQueueNew(8, sizeof(CmdMsg_t), NULL);
  App_Uart_Init();
}
