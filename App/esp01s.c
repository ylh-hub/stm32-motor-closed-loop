#include "esp01s.h"
#include "app_state.h"
#include "app_uart.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

/* ===== ESP01S 远程测控（USART3: PB10=TX, PB11=RX，115200） ===== */
static UART_HandleTypeDef s_huart3;
static uint8_t s_esp_rx_byte;
static uint8_t s_esp_rx_ring[256];
static volatile uint16_t s_esp_ring_w = 0, s_esp_ring_r = 0;
static char s_esp_buf[512];
static uint16_t s_esp_buf_len = 0;
static volatile uint8_t s_esp_tcp_ok = 0;

static const osThreadAttr_t s_taskCommAttr = {
  .name = "taskComm",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};

static void ESP_Init(void);
static uint8_t ESP_Cmd(const char *cmd, const char *expect, uint32_t timeout);
static void StartTaskComm(void *argument);

void TaskComm_Create(void)
{
  (void)osThreadNew(StartTaskComm, NULL, &s_taskCommAttr);
}

/* 串口3 + 中断接收初始化 */
static void ESP_Init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();

  /* PB10 = USART3_TX 复用推挽；PB11 = USART3_RX 输入上拉 */
  g.Pin = GPIO_PIN_10;
  g.Mode = GPIO_MODE_AF_PP;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &g);
  g.Pin = GPIO_PIN_11;
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &g);

  s_huart3.Instance = USART3;
  s_huart3.Init.BaudRate = 115200;
  s_huart3.Init.WordLength = UART_WORDLENGTH_8B;
  s_huart3.Init.StopBits = UART_STOPBITS_1;
  s_huart3.Init.Parity = UART_PARITY_NONE;
  s_huart3.Init.Mode = UART_MODE_TX_RX;
  s_huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  s_huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  HAL_UART_Init(&s_huart3);

  HAL_NVIC_SetPriority(USART3_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  HAL_UART_Receive_IT(&s_huart3, &s_esp_rx_byte, 1);
}

void USART3_IRQHandler(void)
{
  HAL_UART_IRQHandler(&s_huart3);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    s_esp_rx_ring[s_esp_ring_w] = s_esp_rx_byte;
    s_esp_ring_w = (uint16_t)((s_esp_ring_w + 1) % sizeof(s_esp_rx_ring));
    HAL_UART_Receive_IT(&s_huart3, &s_esp_rx_byte, 1);
  }
}

static void ESP_SetBaud(uint32_t baud)
{
  s_huart3.Init.BaudRate = baud;
  HAL_UART_Init(&s_huart3);
  HAL_UART_Receive_IT(&s_huart3, &s_esp_rx_byte, 1);
}

/* 把 s_esp_buf 前 36 字节打成十六进制，便于看模块有没回数据 */
static void ESP_DumpHex(const char *tag)
{
  char hx[120];
  uint16_t i, dn = s_esp_buf_len;
  int k = 0;
  if (dn > 36) dn = 36;
  for (i = 0; i < dn; i++) k += snprintf(hx + k, sizeof(hx) - (size_t)k, "%02X ", (unsigned char)s_esp_buf[i]);
  hx[k] = 0;
  app_printf("esp %s: %u B [%s]\r\n", tag, (unsigned)s_esp_buf_len, hx);
}

/* 读空环形缓冲并追加到 s_esp_buf */
static void ESP_Collect(void)
{
  while (s_esp_ring_r != s_esp_ring_w)
  {
    uint8_t b = s_esp_rx_ring[s_esp_ring_r];
    s_esp_ring_r = (uint16_t)((s_esp_ring_r + 1) % sizeof(s_esp_rx_ring));
    if (s_esp_buf_len < sizeof(s_esp_buf) - 1) s_esp_buf[s_esp_buf_len++] = (char)b;
  }
  s_esp_buf[s_esp_buf_len] = 0;
}

/* 发 AT 指令并等待 expect 出现（expect=NULL 则等到超时） */
static uint8_t ESP_Cmd(const char *cmd, const char *expect, uint32_t timeout)
{
  uint32_t t0;
  s_esp_buf_len = 0;
  s_esp_ring_r = s_esp_ring_w;
  HAL_UART_Transmit(&s_huart3, (uint8_t *)cmd, (uint16_t)strlen(cmd), 300);
  t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < timeout)
  {
    ESP_Collect();
    if (expect == NULL) return 0;
    if (strstr(s_esp_buf, expect) != NULL) return 1;
    osDelay(10);
  }
  return 0;
}

/* 通过 TCP 连接 0 发送一条数据 */
static uint8_t ESP_TcpSend(const char *data)
{
  char cmd[32];
  uint32_t t0;
  int n = (int)strlen(data);
  if (!s_esp_tcp_ok) return 0;
  snprintf(cmd, sizeof(cmd), "AT+CIPSEND=0,%d\r\n", n);
  if (!ESP_Cmd(cmd, ">", 800)) return 0;
  s_esp_buf_len = 0;
  s_esp_ring_r = s_esp_ring_w;
  HAL_UART_Transmit(&s_huart3, (uint8_t *)data, (uint16_t)n, 500);
  t0 = HAL_GetTick();
  while ((HAL_GetTick() - t0) < 1200)
  {
    ESP_Collect();
    if (strstr(s_esp_buf, "SEND OK") != NULL) return 1;
    osDelay(10);
  }
  return 0;
}

/* 解析一行（可能是 AT 应答或 +IPD 数据） */
static void Comm_HandleLine(char *ln)
{
  char *p;
  CmdMsg_t msg;
  int v;
  if (strstr(ln, "CONNECT") != NULL) s_esp_tcp_ok = 1;
  if (strstr(ln, "CLOSED") != NULL)  s_esp_tcp_ok = 0;

  p = strstr(ln, "TGT=");
  if (p != NULL)
  {
    v = atoi(p + 4);
    msg.type = 0; msg.val = v;
    osMessageQueuePut(g_cmd_queue, &msg, 0, 0);
  }
  p = strstr(ln, "RUN=");
  if (p != NULL)
  {
    v = atoi(p + 4);
    msg.type = 1; msg.val = v;
    osMessageQueuePut(g_cmd_queue, &msg, 0, 0);
  }
}

/* 通信任务：初始化 ESP01S（AP 热点 + TCP 服务器 8080），收发远程命令与遥测 */
static void StartTaskComm(void *argument)
{
  char ln[160], tx[96];
  uint16_t ln_len = 0;
  uint8_t b, ok;
  uint32_t last_tx;
  int try_n;
  uint16_t i, dn;
  char hx[100];
  int k;

  ESP_Init();
  osDelay(200);

  /* 先用 74880 听 1.2 秒：ESP8266 上电启动信息固定 74880，有数据说明接线/供电正常 */
  ESP_SetBaud(74880);
  s_esp_buf_len = 0;
  s_esp_ring_r = s_esp_ring_w;
  {
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 1200)
    {
      ESP_Collect();
      osDelay(20);
    }
  }
  ESP_DumpHex("sniff74880");
  ESP_SetBaud(115200);
  osDelay(300);

  ok = 0;
  for (try_n = 0; try_n < 5 && !ok; try_n++)
  {
    ok = ESP_Cmd("AT\r\n", "OK", 1000);
  }
  app_printf("esp: AT @115200 = %u (try %d)\r\n", (unsigned)ok, try_n);
  if (!ok)
  {
    dn = s_esp_buf_len; if (dn > 36) dn = 36;
    k = 0;
    for (i = 0; i < dn; i++) k += snprintf(hx + k, sizeof(hx) - (size_t)k, "%02X ", (unsigned char)s_esp_buf[i]);
    hx[k] = 0;
    app_printf("esp raw115200: %u B [%s]\r\n", (unsigned)s_esp_buf_len, hx);
    ESP_SetBaud(9600);
    osDelay(100);
    ok = 0;
    for (try_n = 0; try_n < 5 && !ok; try_n++)
    {
      ok = ESP_Cmd("AT\r\n", "OK", 1000);
    }
    app_printf("esp: AT @9600 = %u (try %d)\r\n", (unsigned)ok, try_n);
    if (!ok)
    {
      dn = s_esp_buf_len; if (dn > 36) dn = 36;
      k = 0;
      for (i = 0; i < dn; i++) k += snprintf(hx + k, sizeof(hx) - (size_t)k, "%02X ", (unsigned char)s_esp_buf[i]);
      hx[k] = 0;
      app_printf("esp raw9600: %u B [%s]\r\n", (unsigned)s_esp_buf_len, hx);
      app_printf("esp: no response, remote disabled\r\n");
      for (;;) osDelay(1000);
    }
    else
    {
      ESP_Cmd("AT+UART_DEF=115200,8,1,0,0\r\n", "OK", 800);
      ESP_SetBaud(115200);
      osDelay(200);
    }
  }

  ESP_Cmd("ATE0\r\n", "OK", 800);
  ok = ESP_Cmd("AT+CWMODE=2\r\n", "OK", 1500);
  app_printf("esp: CWMODE=%u\r\n", (unsigned)ok);
  ESP_Cmd("AT+RST\r\n", "ready", 3000);
  osDelay(700);
  ok = ESP_Cmd("AT+CWSAP=\"MotorCtrl\",\"12345678\",6,3\r\n", "OK", 3000);
  app_printf("esp: CWSAP=%u\r\n", (unsigned)ok);
  ESP_Cmd("AT+CIPMUX=1\r\n", "OK", 800);
  ok = ESP_Cmd("AT+CIPSERVER=1,8080\r\n", "OK", 1500);
  app_printf("esp: server=%u\r\n", (unsigned)ok);
  ESP_Cmd("AT+UART_DEF=115200,8,1,0,0\r\n", "OK", 800);
  last_tx = HAL_GetTick();

  for (;;)
  {
    /* 1. 收：从环形缓冲取字节按行解析 */
    while (s_esp_ring_r != s_esp_ring_w)
    {
      b = s_esp_rx_ring[s_esp_ring_r];
      s_esp_ring_r = (uint16_t)((s_esp_ring_r + 1) % sizeof(s_esp_rx_ring));
      if (b == '\n')
      {
        ln[ln_len] = 0;
        Comm_HandleLine(ln);
        ln_len = 0;
      }
      else if (b != '\r')
      {
        if (ln_len < sizeof(ln) - 1) ln[ln_len++] = (char)b;
      }
    }
    /* 2. 发：每秒上报一帧遥测 */
    if ((HAL_GetTick() - last_tx) >= 1000)
    {
      last_tx = HAL_GetTick();
      if (s_esp_tcp_ok)
      {
        snprintf(tx, sizeof(tx), "TGT=%ld,ACT=%ld,PWM=%ld,RUN=%u,AL=%u\r\n",
                 (long)g_tgt, (long)g_act, (long)g_pwm, (unsigned)g_run, (unsigned)g_alarm);
        if (!ESP_TcpSend(tx)) s_esp_tcp_ok = 0;
      }
    }
    osDelay(20);
  }
}
