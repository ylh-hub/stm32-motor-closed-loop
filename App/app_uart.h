#ifndef __APP_UART_H
#define __APP_UART_H

#include "main.h"

/* 创建串口打印互斥锁（在使用 app_printf 的任务启动前调用） */
void App_Uart_Init(void);

/* 带互斥锁的 printf：多个任务同时打印时不会互相打断（走 USART1，115200） */
void app_printf(const char *fmt, ...);

#endif /* __APP_UART_H */
