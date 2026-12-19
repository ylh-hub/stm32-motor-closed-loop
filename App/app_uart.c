#include "app_uart.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

/* 串口打印互斥锁 */
static osMutexId_t s_uart_mutex = NULL;

void App_Uart_Init(void)
{
  s_uart_mutex = osMutexNew(NULL);
}

/* printf 重定向到 USART1（Keil 需勾选 Use MicroLIB） */
int fputc(int ch, FILE *f)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFFFFFF);
  return ch;
}

/* 带互斥锁的 printf：多个任务同时打印时不会互相打断 */
void app_printf(const char *fmt, ...)
{
  char buf[128];
  va_list ap;
  int n;
  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n <= 0) return;
  if (n > (int)sizeof(buf) - 1) n = (int)sizeof(buf) - 1;
  if (s_uart_mutex != NULL) osMutexAcquire(s_uart_mutex, osWaitForever);
  HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)n, 200);
  if (s_uart_mutex != NULL) osMutexRelease(s_uart_mutex);
}
