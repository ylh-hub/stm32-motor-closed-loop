#include "control.h"
#include "app_state.h"
#include "app_uart.h"
#include "motor.h"
#include "ec11.h"
#include "ir_sensor.h"
#include "pid.h"
#include "storage.h"
#include "cmsis_os.h"

/* 控制任务的 100ms 节拍计数 */
#define CONTROL_TICK_MS        100
#define CONTROL_PRINT_EVERY    2     /* 每 200ms 打印一行状态 */
#define CONTROL_RT_EVERY       10    /* 每 1 秒打印一次运行时长 */
#define CONTROL_SAVE_DELAY     10    /* 目标变化后停手 1 秒保存 */
#define CONTROL_SAVE_PERIOD    600   /* 最长每 60 秒保存一次 */
#define CONTROL_SAVE_MIN_GAP   5     /* 两次保存最小间隔 0.5 秒 */
#define CONTROL_TARGET_MIN     40
#define CONTROL_TARGET_MAX_DEF 10    /* 校准值过小时的下限保护 */

typedef struct
{
  int32_t  last_tgt;      /* 上次比较的目标值 */
  uint32_t dirty_n;       /* 目标变化时的节拍号 */
  uint32_t last_save_n;   /* 上次触发保存的节拍号 */
  uint8_t  dirty;         /* 目标已变化，等待保存 */
} SaveSched_t;

static void StartTaskPrint(void *argument);

static const osThreadAttr_t s_taskPrintAttr = {
  .name = "taskPrint",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* 处理远程命令队列：TGT=xxx 改目标（限幅 40~base）、RUN=0/1 启停 */
static void Control_ApplyRemoteCommands(int32_t *target, int32_t base)
{
  CmdMsg_t msg;

  while (osMessageQueueGet(g_cmd_queue, &msg, NULL, 0) == osOK)
  {
    if (msg.type == 0)
    {
      if (msg.val < CONTROL_TARGET_MIN) msg.val = CONTROL_TARGET_MIN;
      if (msg.val > base)               msg.val = base;
      *target = msg.val;
    }
    else if (msg.type == 1)
    {
      g_run = (uint8_t)(msg.val ? 1 : 0);
    }
  }
}

/* 掉电保存调度：旋钮/远程停手 1 秒后或每 60 秒向人机任务发一次写请求 */
static void Control_SaveScheduler(SaveSched_t *s, int32_t target, uint32_t rt_s, int n)
{
  if (target != s->last_tgt)
  {
    s->last_tgt = target;
    s->dirty = 1;
    s->dirty_n = (uint32_t)n;
  }
  if (((s->dirty) && (((uint32_t)n - s->dirty_n) >= CONTROL_SAVE_DELAY)) ||
      (((uint32_t)n - s->last_save_n) >= CONTROL_SAVE_PERIOD))
  {
    if ((((uint32_t)n - s->last_save_n) >= CONTROL_SAVE_MIN_GAP) && g_save_req == 0)
    {
      g_save_tgt = target;
      g_save_rt = rt_s;
      g_save_req = 1;
      s->last_save_n = (uint32_t)n;
      s->dirty = 0;
    }
  }
}

/* 周期打印：状态（200ms 一次）+ 运行时长（1 秒一次） */
static void Control_LogPeriodic(int n, int32_t target, int32_t actual, int32_t pwm,
                                uint8_t run, uint32_t ir, uint8_t alarm, uint32_t rt_s)
{
  if ((n % CONTROL_PRINT_EVERY) == 0)
  {
    app_printf("tgt=%ld act=%ld pwm=%ld run=%u ir=%lu al=%u\r\n",
               (long)target, (long)actual, (long)pwm, (unsigned)run,
               (unsigned long)ir, (unsigned)alarm);
  }
  if ((n % CONTROL_RT_EVERY) == 0)
  {
    app_printf("rt=%lu s\r\n", (unsigned long)rt_s);
  }
}

static void Control_PrintSaved(void)
{
  if (g_saved_flag)
  {
    g_saved_flag = 0;
    app_printf("flash: saved tgt=%ld rt=%lu s\r\n", (long)g_save_tgt, (unsigned long)g_save_rt);
  }
}

void TaskPrint_Create(void)
{
  (void)osThreadNew(StartTaskPrint, NULL, &s_taskPrintAttr);
}

/* 电机控制任务：开机校准 -> 100ms 闭环循环（旋钮/远程/红外/PID/保存/日志） */
void StartTaskPrint(void *argument)
{
  int32_t target, actual, pwm, base;
  uint32_t ir, ir_base;
  uint32_t rt_ticks = 0, rt_s = 0;
  int n;
  uint8_t has_saved, alarm;
  PID_t pid;
  SaveData_t sd;
  SaveSched_t sched = { -1, 0, 0, 0 };

  /* ---- 外设初始化 ---- */
  Motor_Init();
  EC11_Init();
  IR_Init();

  /* ---- W25Q：上电读回上次保存的目标与运行时长 ---- */
  has_saved = Storage_Init(&sd);
  rt_ticks = has_saved ? (sd.runtime_s * 10) : 0;

  /* TB6612 方向：正转 */
  Motor_SetDirection(1);

  /* ---- 0. 红外无遮挡基准值（开机时传感器前应无遮挡） ---- */
  osDelay(200);
  ir_base = IR_ReadAverage();
  app_printf("ir_base=%lu\r\n", (unsigned long)ir_base);

  /* ---- 1. 开环校准：60% 占空比跑 1.5 秒，测出基准速度 ---- */
  base = Motor_CalibrateBase();
  app_printf("calib: base=%ld (cnt/100ms)\r\n", (long)base);
  if (base < CONTROL_TARGET_MAX_DEF) base = CONTROL_TARGET_MAX_DEF;

  /* ---- 2. 闭环：恢复上次目标（合法范围内）否则取基准的一半 ---- */
  if (has_saved && sd.target >= CONTROL_TARGET_MIN && sd.target <= base)
  {
    target = sd.target;
  }
  else
  {
    target = base / 2;
  }

  PID_Init(&pid, 18.0f, 3.0f, 3.0f);
  n = 0;

  for (;;)
  {
    osDelay(CONTROL_TICK_MS);

    /* 1. 测速增量 + 旋钮 + 远程命令 */
    actual = Motor_ReadDelta();
    target = EC11_UpdateTarget(target, base);
    Control_ApplyRemoteCommands(&target, base);

    /* 2. 红外检测 + 遮挡报警 */
    ir = IR_ReadAverage();
    alarm = IR_UpdateAlarm(ir, ir_base);

    /* 3. PID（运行且未报警才闭环，否则软停车） */
    pwm = PID_Calc(&pid, target, actual, base, (uint8_t)(g_run && !alarm));
    Motor_SetPwm(pwm);

    /* 4. 给显示/通信任务的数据快照 */
    g_tgt = target;
    g_act = actual;
    g_pwm = pwm;

    /* 5. 运行时长统计（仅运行且未报警时累计） */
    if (g_run && !alarm)
    {
      rt_ticks++;
      rt_s = rt_ticks / 10;
    }

    n++;

    /* 6. 掉电保存调度 + 日志 */
    Control_SaveScheduler(&sched, target, rt_s, n);
    Control_PrintSaved();
    Control_LogPeriodic(n, target, actual, pwm, g_run, ir, alarm, rt_s);
  }
}
