# STM32 电机闭环调速与远程测控系统

基于 **STM32F103RCT6 + FreeRTOS** 的直流电机闭环调速装置：编码器实时测速 → 速度环 PID → TB6612 输出 20kHz PWM 驱动电机；集成 EC11 旋钮/按键本地操作、OLED 实时显示、红外遮挡报警保护、W25Q Flash 掉电保存，以及 ESP01S WiFi 热点 + TCP 远程遥测与遥控。

> 项目文档见 [`docs/`](docs/)：立项表、系统框图（drawio / pdf / png）。

## 功能一览

| 功能 | 说明 |
|---|---|
| 闭环调速 | TIM2 编码器接口 4 倍频测速 → 位置式 PID（Kp=18, Ki=3, Kd=3）→ TIM4_CH3 输出 20kHz PWM 驱动 TB6612；带输出限幅（≤2300，约 64%）、积分限幅（±900）、斜坡限幅（±150/100ms）；上电自动 60% 占空比开环校准基准转速，目标范围 40 ~ base |
| 本地人机交互 | EC11 旋钮每格 ±8 调目标转速；EC11 按键一键启停（30ms 消抖）；OLED 显示 `TGT / ACT / PWM`、运行状态（`RUN/STOP/ALRM`）与跟随进度条；LED1 运行指示、LED2 遮挡报警 |
| 红外遮挡保护 | 红外模块 AO → PB1（ADC1_IN9），DMA1_Channel1 循环搬运 16 点求均值；偏离开机基准 > 600 连续 3 拍判为遮挡：电机软停、蜂鸣器响、LED2 闪烁、OLED 显示 `ALRM`；移开自动恢复运行 |
| 掉电保存 | W25Q64（SPI2，驱动兼容 W25Q128）保存目标转速、累计运行时长、PID 系数并带校验和；目标变化停手 1 秒后或每 60 秒保存一次（写入放在低优先级任务，不打断 100ms 控制节拍）；上电自动读回续跑 |
| 远程测控 | ESP01S（USART3，AT 指令）自建 AP 热点 `MotorCtrl`（密码 `12345678`）与 TCP 服务器 `192.168.4.1:8080`；每秒上报遥测帧，支持远程改目标、启停 |

## 硬件平台与引脚分配

主控：STM32F103RCT6 核心板 + 自绘项目开发板（72MHz，FreeRTOS CMSIS-RTOS V2）。

| 模块 | 引脚 | 用途 |
|---|---|---|
| TB6612 电机驱动 | PWMA=PB8(TIM4_CH3, 20kHz)，AIN1=PA3，AIN2=PA2 | 20kHz PWM + 方向控制 |
| 编码电机（霍尔编码器） | A=PA0(TIM2_CH1)，B=PA1(TIM2_CH2) | 4 倍频测速反馈 |
| EC11 旋转编码器 | S1=PA6(TIM3_CH1)，S2=PA7(TIM3_CH2)，按键=PB0 | 调目标转速、启停 |
| OLED 0.96"（软件 IIC） | SCL=PB6，SDA=PB7 | 转速 / 状态 / 进度条显示 |
| 红外遮挡模块 | AO → PB1（ADC1_IN9）+ DMA1_Ch1 | 遮挡检测（模块供电 3.3V） |
| 蜂鸣器 | PA8（高电平响） | 遮挡报警 |
| LED | LED1=PA15（运行），LED2=PB3（报警），PB4/PB5 备用 | 状态指示 |
| W25Q64/128 Flash | SPI2：CS=PB12，SCK=PB13，MISO=PB14，MOSI=PB15 | 掉电保存 |
| ESP01S WiFi | USART3：TX=PB10，RX=PB11 | AT 指令、热点、TCP 遥测 |
| CH340 USB 串口 | USART1：PA9/PA10，115200 | 调试日志（printf 重定向） |
| 调试口 | SWD（PA13/PA14）+ J-Link | 下载与调试 |

## 软件架构

基于 STM32CubeMX 生成外设骨架 + Keil MDK-ARM 编译。业务逻辑拆分在 `App/` 目录，`main.c` 仅保留初始化与任务创建，**实现改造在重构后功能与输出保持等价**。

三个 FreeRTOS 任务：

| 任务 | 优先级 | 周期 | 职责 |
|---|---|---|---|
| `taskPrint`（控制） | Normal | 100ms | 编码器测速、EC11 旋钮/远程命令、红外检测、PID 计算、输出 PWM、时长统计、Flash 保存调度 |
| `taskLed`（人机） | Low | 10ms 扫描 / 250ms 刷新 | EC11 按键消抖切换启停、响应 Flash 写请求、刷 OLED 与状态灯 |
| `taskComm`（通信） | BelowNormal | 20ms 轮询 + 1s 遥测 | ESP01S AT 初始化（热点 + TCP 服务器）、接收解析 `+IPD` 命令入队、每秒上报遥测 |

任务间通信与同步：

- **命令队列** `osMessageQueue`：`taskComm` 解析远程 `TGT=xxx` / `RUN=x` 后投递，控制任务在 100ms 节拍内消费；
- **互斥锁** `osMutex`：`app_printf` 串口打印互斥，避免多任务日志交叉；
- **USART3 接收中断 + 256B 环形缓冲**：中断只存字节，任务上下文按行拼装解析。

### 目录结构

```
00_rtos_template/
├── App/                 # 业务逻辑（重构拆分）
│   ├── app_state.c/.h   # 任务间共享状态、命令队列、App_Init
│   ├── app_uart.c/.h    # printf 重定向、带互斥锁的 app_printf
│   ├── motor.c/.h       # TIM4 PWM / TIM2 编码器、方向、开环校准
│   ├── ec11.c/.h        # TIM3 编码器旋钮目标调节、按键扫描消抖
│   ├── ir_sensor.c/.h   # ADC+DMA 红外采样、遮挡判定、蜂鸣器
│   ├── pid.c/.h         # 位置式 PID、限幅与软停车
│   ├── storage.c/.h     # W25Q 掉电保存（魔数 + 校验和）
│   ├── display.c/.h     # OLED 界面与 LED 状态
│   ├── control.c/.h     # 控制任务（闭环主循环 + 保存调度）
│   ├── hmi.c/.h         # 人机任务（按键 + 显示 + 写 Flash）
│   └── esp01s.c/.h      # ESP01S 通信任务（AT、热点、TCP、遥测）
├── Core/                # CubeMX 生成（main.c 仅流程编排、时钟、外设初始化）
├── HardWare/            # OLED 驱动、W25QXX 驱动、uart1.h 桥接
├── Drivers/ · Middlewares/   # ST HAL + FreeRTOS
├── MDK-ARM/             # Keil 工程（00_rtos_template.uvprojx）
├── docs/                # 立项表、系统框图
└── 00_rtos_template.ioc # CubeMX 配置
```

## 遥控协议（TCP 8080，纯文本）

- 遥测帧（每秒一条，`\r\n` 结尾）：
  `TGT=100,ACT=95,PWM=1225,RUN=1,AL=0`
  - `TGT` 目标转速、`ACT` 实际转速（单位：编码器计数/100ms）
  - `PWM` 当前比较值（0~3599 对应 0~100%，软件上限 2300）
  - `RUN` 1=运行 / 0=停止；`AL` 1=遮挡报警 / 0=正常
- 下行命令（`\r\n` 结尾）：
  - `TGT=150`：目标转速（自动限幅 40 ~ 校准基准）
  - `RUN=0`：软停车；`RUN=1`：恢复运行

使用方式：手机/电脑连接 WiFi 热点 `MotorCtrl`（密码 `12345678`），用网络调试助手选 **TCP Client** 连接 `192.168.4.1:8080`。

## 构建与烧录

1. 环境：Keil MDK-ARM 5（需安装 `Keil.STM32F1xx_DFP` 器件包）、STM32CubeMX 6.x（仅当需改引脚配置时用到）。
2. 打开 `MDK-ARM/00_rtos_template.uvprojx`，确认 `Options for Target → Target` 已勾选 **Use MicroLIB**（printf 重定向需要）。
3. F7 编译（0 Error / 0 Warning），F8 通过 J-Link（SWD）下载或使用 hex 经 CH340/FLYMCU 下载。
4. 串口助手连接 USART1（115200，8-N-1）可看到开机日志：Flash 识别与读回 `flash: found tgt=... rt=... s`、红外基准 `ir_base=`、校准 `calib: base=`、ESP 初始化 `esp: AT @115200=1 / CWMODE / CWSAP / server`，之后每 200ms 输出一行 `tgt=... act=... pwm=... run=... ir=... al=...`。

### 硬件跳线备忘（项目开发板）

- SW3（ESP 启动模式）三位拨码**全 OFF** 为正常模式（全 ON 会拉低 IO0 进入烧录模式）；
- H14 选择 F103 侧：两帽横跨右两列（TX3/RX3 ↔ 中间列）；H16 两帽横跨左两列（$2N ↔ WIFI-RX/TX）；
- H16 旁的 WIFI 供电跳线选 3V3（ESP 由 `VCC3V3-WIFI` 3.3V 供电）；
- 红外模块 AO 接最右 ADC 座（U14）的 AO 针，模块 VCC 用 3.3V；
- 外接 5V 先上电，再按核心板复位（保证红外模块上电后再采基准，否则会误报遮挡）。

## 实测结果

- 目标 100 时稳态 `act≈95~100`（跟随 ≥95%），`PWM≈1225`；目标 150 时 `act≈144~151`；
- 目标阶跃约 0.8s 到位，斜坡限幅下无过冲；
- 红外遮挡约 0.3s 内判定：`pwm` 按 150/100ms 斜坡降至 0 停机，蜂鸣器响 + LED2 闪，移开后自动爬升恢复；
- 修改目标后 1s 自动保存，复位后 `flash: found` 恢复目标与累计运行时长；
- ESP01S 热点 + TCP 遥测/命令、重启后掉电数据恢复均实测通过。

## 说明

- 舵机抬杆因定时器引脚被电机编码器/EC11 占用而取消，遮挡报警改为蜂鸣器 + LED2 声光报警（立项表已同步）。
- CAN 按课程要求未涉及；蓝牙接口（USART2）预留。
