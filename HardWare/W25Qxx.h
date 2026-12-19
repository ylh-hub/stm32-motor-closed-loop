/**
  ******************************************************************************
  * @file    w25qxx.h
  * @brief   W25QXX 系列 SPI Flash 通用驱动（支持 W25Q32 / W25Q64 / W25Q128）
  *          硬件平台：STM32F103RCT6，SPI2 默认引脚
  *          CS=PB12, SCK=PB13, MISO=PB14, MOSI=PB15
  *
  *  芯片自动识别：初始化时读取 JEDEC ID，自动匹配容量参数
  *    W25Q32  -> 4MB,   512扇区,  JEDEC=0xEF4016, DeviceID=0x15
  *    W25Q64  -> 8MB,   2048扇区, JEDEC=0xEF4017, DeviceID=0x16
  *    W25Q128 -> 16MB,  4096扇区, JEDEC=0xEF4018, DeviceID=0x17
  ******************************************************************************
  */
#ifndef __W25QXX_H
#define __W25QXX_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* ============================================================================
 * 引脚定义（软件CS，硬件SPI2默认引脚 PB13/PB14/PB15）
 * ========================================================================== */
#define W25QXX_CS_PORT       GPIOB
#define W25QXX_CS_PIN        GPIO_PIN_12
#define W25QXX_CS_DISABLE()  HAL_GPIO_WritePin(W25QXX_CS_PORT, W25QXX_CS_PIN, GPIO_PIN_SET)
#define W25QXX_CS_ENABLE()   HAL_GPIO_WritePin(W25QXX_CS_PORT, W25QXX_CS_PIN, GPIO_PIN_RESET)

/* ============================================================================
 * W25QXX 通用指令集（全系列兼容）
 * ========================================================================== */
#define W25X_WriteEnable       0x06   /* 写使能 */
#define W25X_WriteDisable      0x04   /* 写禁止 */
#define W25X_ReadStatusReg1    0x05   /* 读状态寄存器1 */
#define W25X_ReadStatusReg2    0x35   /* 读状态寄存器2 */
#define W25X_WriteStatusReg    0x01   /* 写状态寄存器 */
#define W25X_ReadData          0x03   /* 读数据 */
#define W25X_FastReadData      0x0B   /* 快速读数据 */
#define W25X_PageProgram       0x02   /* 页编程 */
#define W25X_SectorErase       0x20   /* 扇区擦除（4KB） */
#define W25X_BlockErase32K     0x52   /* 块擦除（32KB） */
#define W25X_BlockErase64K     0xD8   /* 块擦除（64KB） */
#define W25X_ChipErase         0xC7   /* 全片擦除 */
#define W25X_ManufactDeviceID  0x90   /* 读厂商/设备ID */
#define W25X_JedecDeviceID     0x9F   /* 读JEDEC ID */

/* ============================================================================
 * 芯片型号枚举
 * ========================================================================== */
typedef enum
{
    W25QXX_TYPE_UNKNOWN = 0,
    W25QXX_TYPE_W25Q32,
    W25QXX_TYPE_W25Q64,
    W25QXX_TYPE_W25Q128,
} W25QXX_Type_t;

/* ============================================================================
 * 芯片信息结构体（初始化时自动识别并填充）
 * ========================================================================== */
typedef struct
{
    W25QXX_Type_t type;          /* 芯片型号 */
    uint8_t  manufacturer_id;    /* 厂商ID（0xEF=华邦） */
    uint8_t  device_id;          /* 设备ID */
    uint32_t jedec_id;           /* JEDEC ID（24位） */
    uint32_t total_size;         /* 总容量（字节） */
    uint32_t max_addr;           /* 最大地址 */
    uint16_t sector_count;       /* 扇区总数 */
    uint16_t sector_size;        /* 每扇区大小（固定4096） */
    uint16_t page_size;          /* 每页大小（固定256） */
    const char *name;            /* 芯片名称字符串 */
} W25QXX_Info_t;

/* ============================================================================
 * 对外接口函数
 * ========================================================================== */

/**
  * @brief  初始化 W25QXX（GPIO + SPI2 + 自动识别芯片型号）
  * @retval 1=成功, 0=失败（未识别到支持的芯片）
  * @note   SPI2默认引脚：SCK=PB13, MISO=PB14, MOSI=PB15，CS=PB12软件控制。
  *         初始化后通过JEDEC ID自动识别W25Q32/64/128并填充容量参数。
  *         全系列扇区均为4KB，页均为256字节。
  */
uint8_t W25QXX_Init(void);

/**
  * @brief  读取厂商ID和设备ID（0x90指令）
  * @param  Manufacturer_ID: 厂商ID输出（应为0xEF）
  * @param  Device_ID:       设备ID输出
  */
void W25QXX_ReadID(uint8_t *Manufacturer_ID, uint8_t *Device_ID);

/**
  * @brief  读取 JEDEC ID（0x9F指令，3字节）
  * @retval 24位JEDEC ID
  */
uint32_t W25QXX_ReadJEDECID(void);

/**
  * @brief  从指定地址读取任意长度数据
  * @param  addr: 起始地址
  * @param  buf:  接收缓冲区
  * @param  n:    要读取的字节数
  * @retval 实际读取的字节数
  * @note   读操作无页限制，可跨页跨扇区连续读取。
  */
uint32_t W25QXX_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t n);

/**
  * @brief  向指定地址写入任意长度数据（自动跨扇区跨页，读改写）
  * @param  addr: 起始地址
  * @param  buf:  要写入的数据
  * @param  n:    数据长度
  * @retval >=0 实际写入字节数，-1 失败
  * @note   采用"读-改-擦-写"策略，按扇区处理：
  *         读出整个扇区 → 修改缓冲区 → 擦除扇区 → 按页写回。
  *         Flash只能将1写为0，修改数据必须先擦除。
  */
int32_t W25QXX_WriteBytes(uint32_t addr, uint8_t *buf, uint32_t n);

/**
  * @brief  擦除指定扇区（4KB）
  * @param  sector_addr: 扇区内任意地址（自动对齐到扇区起始）
  * @note   擦除后该扇区全部变为0xFF。擦除耗时约45~400ms。
  */
void W25QXX_SectorErase(uint32_t sector_addr);

/**
  * @brief  检查 W25QXX 是否忙（正在写/擦除）
  * @retval 1=忙, 0=空闲
  * @note   读状态寄存器1的BIT0（BUSY位）。
  */
uint8_t W25QXX_IsBusy(void);

/**
  * @brief  获取芯片信息结构体指针（只读）
  * @retval 芯片信息指针
  */
const W25QXX_Info_t *W25QXX_GetInfo(void);

/* ============================================================================
 * RTOS 测试任务
 * ========================================================================== */

/**
  * @brief  W25QXX 硬件测试任务
  * @param  argument: 任务参数
  * @retval 无
  * @note   测试内容：初始化识别 → 读ID → 扇区擦除 → 普通读写 → 跨页读写 → 跨扇区读写。
  *         自动适配当前芯片容量，所有测试地址均在安全范围内。
  */
void StartW25QXXTestTask(void *argument);

#endif /* __W25QXX_H */
