/**
  ******************************************************************************
  * @file    w25qxx.c
  * @brief   W25QXX 系列 SPI Flash 通用驱动实现
  *
  *  硬件连接：
  *    CS#  -> PB12  (通用推挽输出，软件控制)
  *    SCK  -> PB13  (SPI2_SCK，复用推挽，默认引脚)
  *    SO   -> PB14  (SPI2_MISO，浮空输入，默认引脚)
  *    SI   -> PB15  (SPI2_MOSI，复用推挽，默认引脚)
  *
  *  SPI配置：主机模式，全双工，8位，MSB先发，模式0(CPOL=0,CPHA=0)
  *           APB1=36MHz，2分频=18MHz（W25QXX标准读最高80MHz，安全）
  *
  *  【F103 SPI2注意事项】
  *    SPI2默认引脚就是PB13/PB14/PB15，无需重映射。
  *    PB12~PB15均不是调试引脚，无需禁用JTAG。
  *    SPI2挂APB1总线（最大36MHz），不是APB2。
  *
  *  支持芯片（自动识别）：
  *    W25Q32  : 4MB,   512扇区,  JEDEC=0xEF4016, DeviceID=0x15
  *    W25Q64  : 8MB,   2048扇区, JEDEC=0xEF4017, DeviceID=0x16
  *    W25Q128 : 16MB,  4096扇区, JEDEC=0xEF4018, DeviceID=0x17
  ******************************************************************************
  */

#include "w25qxx.h"
#include <string.h>
#include "uart1.h"
#include "cmsis_os2.h"

/* SPI2 句柄（内部使用） */
static SPI_HandleTypeDef hspi2;

/* 芯片信息（运行时自动识别填充） */
static W25QXX_Info_t w25qxx_info;

/* 扇区缓冲区（4KB，W25Q全系列扇区均为4KB） */
static uint8_t sector_buffer[4096];

/* ============================================================================
 * 内部函数（static，不对外暴露）
 * ========================================================================== */

/**
  * @brief  SPI2 全双工收发一个字节
  * @param  txdata: 要发送的字节（读操作时发0xFF作为dummy）
  * @retval 接收到的字节
  * @note   HAL_SPI_TransmitReceive 同时发和收，适合SPI全双工特性。
  */
static uint8_t W25QXX_SPI_ReadWriteByte(uint8_t txdata)
{
    uint8_t rxdata;
    if (HAL_SPI_TransmitReceive(&hspi2, &txdata, &rxdata, 1, HAL_MAX_DELAY) != HAL_OK)
    {
        UART1_PRINTF("[W25QXX] SPI TransmitReceive fail\r\n");
    }
    return rxdata;
}

/**
  * @brief  写使能（写/擦除前必须调用）
  * @retval 无
  * @note   发送0x06指令，将状态寄存器WEL位(bit1)置1。
  *         每次页写/扇区擦除后WEL位会自动清零，下次写操作前需重新使能。
  */
static void W25QXX_WriteEnable(void)
{
    if (W25QXX_IsBusy())
    {
        UART1_PRINTF("[W25QXX] WriteEnable: device busy\r\n");
        return;
    }
    W25QXX_CS_ENABLE();
    W25QXX_SPI_ReadWriteByte(W25X_WriteEnable);
    W25QXX_CS_DISABLE();
}

/**
  * @brief  页编程（写入不超过256字节，且不能跨页边界）
  * @param  addr: 起始地址（必须在同一页内）
  * @param  buf:  要写入的数据
  * @param  n:    数据长度
  * @retval 实际写入的字节数
  * @note   页写只能将1写为0，不能将0写为1（需要先擦除）。
  *         如果写入数据跨越页边界，超出部分会回卷到本页开头，导致数据错误。
  *         因此本函数自动限制n不超过当前页剩余字节。
  */
static uint32_t W25QXX_PageWrite(uint32_t addr, uint8_t *buf, uint32_t n)
{
    /* 计算当前页内剩余空间，自动限制不跨页 */
    uint32_t page_offset = addr % w25qxx_info.page_size;
    uint32_t remain = w25qxx_info.page_size - page_offset;
    if (n > remain) n = remain;
    uint32_t written = n;

    W25QXX_WriteEnable();   /* 写使能 */

    W25QXX_CS_ENABLE();
    W25QXX_SPI_ReadWriteByte(W25X_PageProgram);          /* 页编程指令 */
    W25QXX_SPI_ReadWriteByte((addr >> 16) & 0xFF);       /* 地址高8位 */
    W25QXX_SPI_ReadWriteByte((addr >> 8) & 0xFF);        /* 地址中8位 */
    W25QXX_SPI_ReadWriteByte(addr & 0xFF);               /* 地址低8位 */
    while (n--)
    {
        W25QXX_SPI_ReadWriteByte(*(buf++));              /* 逐字节写入 */
    }
    W25QXX_CS_DISABLE();

    while (W25QXX_IsBusy());  /* 等待页编程完成（约0.4~3ms） */

    return written;
}

/* ============================================================================
 * 初始化与芯片自动识别
 * ========================================================================== */

uint8_t W25QXX_Init(void)
{
    /* ---- 1. 开启时钟 ---- */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SPI2_CLK_ENABLE();
    /* SPI2默认引脚无需重映射，不需要开AFIO时钟 */

    /* ---- 2. 配置SPI引脚 ---- */
    GPIO_InitTypeDef GPIO_Init = {0};

    /* SCK=PB13, MOSI=PB15 复用推挽 */
    GPIO_Init.Mode  = GPIO_MODE_AF_PP;
    GPIO_Init.Pin   = GPIO_PIN_13 | GPIO_PIN_15;
    GPIO_Init.Pull  = GPIO_NOPULL;
    GPIO_Init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_Init);

    /* MISO=PB14 浮空输入 */
    GPIO_Init.Mode = GPIO_MODE_INPUT;
    GPIO_Init.Pin  = GPIO_PIN_14;
    HAL_GPIO_Init(GPIOB, &GPIO_Init);

    /* CS=PB12 通用推挽输出 */
    GPIO_Init.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_Init.Pin   = W25QXX_CS_PIN;
    GPIO_Init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(W25QXX_CS_PORT, &GPIO_Init);

    /* ---- 3. 配置SPI2 ---- */
    hspi2.Instance               = SPI2;
    hspi2.Init.Mode              = SPI_MODE_MASTER;          /* 主机模式 */
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;  /* APB1=36M / 2 = 18MHz */
    hspi2.Init.CLKPhase          = SPI_PHASE_1EDGE;          /* 模式0：CPHA=0 */
    hspi2.Init.CLKPolarity       = SPI_POLARITY_LOW;         /* 模式0：CPOL=0 */
    hspi2.Init.DataSize          = SPI_DATASIZE_8BIT;        /* 8位数据帧 */
    hspi2.Init.Direction         = SPI_DIRECTION_2LINES;     /* 全双工 */
    hspi2.Init.FirstBit          = SPI_FIRSTBIT_MSB;         /* 高位先发 */
    hspi2.Init.NSS               = SPI_NSS_SOFT;             /* 软件NSS（用PB12） */
    hspi2.Init.TIMode            = SPI_TIMODE_DISABLE;       /* 标准SPI */
    hspi2.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial     = 7;

    if (HAL_SPI_Init(&hspi2) != HAL_OK)
    {
        UART1_PRINTF("[W25QXX] HAL_SPI_Init fail\r\n");
        return 0;
    }

    /* ---- 4. 默认拉高CS，取消片选 ---- */
    W25QXX_CS_DISABLE();

    /* ---- 5. 读取JEDEC ID，自动识别芯片型号 ---- */
    uint32_t jedec = W25QXX_ReadJEDECID();
    UART1_PRINTF("[W25QXX] JEDEC ID: 0x%06lX\r\n", jedec);

    /* 初始化公共参数（全系列固定） */
    memset(&w25qxx_info, 0, sizeof(w25qxx_info));
    w25qxx_info.jedec_id    = jedec;
    w25qxx_info.sector_size = 4096;   /* 全系列扇区固定4KB */
    w25qxx_info.page_size   = 256;    /* 全系列页固定256B */

    /* 根据JEDEC ID匹配芯片 */
    switch (jedec)
    {
        case 0xEF4016:  /* W25Q32 */
            w25qxx_info.type           = W25QXX_TYPE_W25Q32;
            w25qxx_info.manufacturer_id = 0xEF;
            w25qxx_info.device_id      = 0x15;
            w25qxx_info.total_size     = 4UL * 1024 * 1024;   /* 4MB */
            w25qxx_info.sector_count   = 512;
            w25qxx_info.name           = "W25Q32";
            break;

        case 0xEF4017:  /* W25Q64 */
            w25qxx_info.type           = W25QXX_TYPE_W25Q64;
            w25qxx_info.manufacturer_id = 0xEF;
            w25qxx_info.device_id      = 0x16;
            w25qxx_info.total_size     = 8UL * 1024 * 1024;   /* 8MB */
            w25qxx_info.sector_count   = 2048;
            w25qxx_info.name           = "W25Q64";
            break;

        case 0xEF4018:  /* W25Q128 */
            w25qxx_info.type           = W25QXX_TYPE_W25Q128;
            w25qxx_info.manufacturer_id = 0xEF;
            w25qxx_info.device_id      = 0x17;
            w25qxx_info.total_size     = 16UL * 1024 * 1024;  /* 16MB */
            w25qxx_info.sector_count   = 4096;
            w25qxx_info.name           = "W25Q128";
            break;

        default:
            w25qxx_info.type = W25QXX_TYPE_UNKNOWN;
            w25qxx_info.name = "UNKNOWN";
            UART1_PRINTF("[W25QXX] Unsupported chip, JEDEC=0x%06lX\r\n", jedec);
            return 0;
    }

    w25qxx_info.max_addr = w25qxx_info.total_size - 1;

    UART1_PRINTF("[W25QXX] Detected: %s, %luMB, %u sectors, max_addr=0x%06lX\r\n",
                 w25qxx_info.name,
                 w25qxx_info.total_size / (1024 * 1024),
                 w25qxx_info.sector_count,
                 w25qxx_info.max_addr);
    return 1;
}

/* ============================================================================
 * ID 读取
 * ========================================================================== */

void W25QXX_ReadID(uint8_t *Manufacturer_ID, uint8_t *Device_ID)
{
    W25QXX_CS_ENABLE();
    W25QXX_SPI_ReadWriteByte(W25X_ManufactDeviceID);  /* 0x90 指令 */
    W25QXX_SPI_ReadWriteByte(0x00);                   /* 24位地址：0x000000 */
    W25QXX_SPI_ReadWriteByte(0x00);
    W25QXX_SPI_ReadWriteByte(0x00);
    *Manufacturer_ID = W25QXX_SPI_ReadWriteByte(0xFF); /* 读厂商ID */
    *Device_ID       = W25QXX_SPI_ReadWriteByte(0xFF); /* 读设备ID */
    W25QXX_CS_DISABLE();
}

uint32_t W25QXX_ReadJEDECID(void)
{
    uint8_t buf[3];
    W25QXX_CS_ENABLE();
    W25QXX_SPI_ReadWriteByte(W25X_JedecDeviceID);  /* 0x9F 指令 */
    buf[0] = W25QXX_SPI_ReadWriteByte(0xFF);  /* 厂商ID   = 0xEF */
    buf[1] = W25QXX_SPI_ReadWriteByte(0xFF);  /* 内存类型 = 0x40 */
    buf[2] = W25QXX_SPI_ReadWriteByte(0xFF);  /* 容量ID   = 0x16/0x17/0x18 */
    W25QXX_CS_DISABLE();
    return ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
}

/* ============================================================================
 * 状态查询
 * ========================================================================== */

uint8_t W25QXX_IsBusy(void)
{
    W25QXX_CS_ENABLE();
    W25QXX_SPI_ReadWriteByte(W25X_ReadStatusReg1);  /* 读SR1指令 */
    uint8_t sr1 = W25QXX_SPI_ReadWriteByte(0xFF);    /* 读SR1值 */
    W25QXX_CS_DISABLE();
    return (sr1 & 0x01);  /* BIT0=BUSY：1=正在写/擦除，0=空闲 */
}

/* ============================================================================
 * 读数据
 * ========================================================================== */

uint32_t W25QXX_ReadBytes(uint32_t addr, uint8_t *buf, uint32_t n)
{
    if (w25qxx_info.type == W25QXX_TYPE_UNKNOWN) return 0;
    if (addr > w25qxx_info.max_addr) return 0;

    /* 限制不超过芯片最大地址空间 */
    uint32_t max_n = w25qxx_info.total_size - addr;
    if (n > max_n) n = max_n;

    uint32_t read_bytes = n;

    W25QXX_CS_ENABLE();
    W25QXX_SPI_ReadWriteByte(W25X_ReadData);          /* 读数据指令 */
    W25QXX_SPI_ReadWriteByte((addr >> 16) & 0xFF);     /* 地址高8位 */
    W25QXX_SPI_ReadWriteByte((addr >> 8) & 0xFF);      /* 地址中8位 */
    W25QXX_SPI_ReadWriteByte(addr & 0xFF);             /* 地址低8位 */
    while (n--)
    {
        *(buf++) = W25QXX_SPI_ReadWriteByte(0xFF);     /* 发dummy，收数据 */
    }
    W25QXX_CS_DISABLE();

    return read_bytes;
}

/* ============================================================================
 * 擦除
 * ========================================================================== */

void W25QXX_SectorErase(uint32_t sector_addr)
{
    /* 地址对齐到扇区起始（低12位清零） */
    sector_addr &= ~(w25qxx_info.sector_size - 1);

    W25QXX_WriteEnable();   /* 写使能 */

    W25QXX_CS_ENABLE();
    W25QXX_SPI_ReadWriteByte(W25X_SectorErase);         /* 扇区擦除指令 */
    W25QXX_SPI_ReadWriteByte((sector_addr >> 16) & 0xFF);
    W25QXX_SPI_ReadWriteByte((sector_addr >> 8) & 0xFF);
    W25QXX_SPI_ReadWriteByte(sector_addr & 0xFF);
    W25QXX_CS_DISABLE();

    while (W25QXX_IsBusy());  /* 等待擦除完成（约45~400ms） */
}

/* ============================================================================
 * 写数据（任意长度，读改写，自动跨扇区跨页）
 * ========================================================================== */

int32_t W25QXX_WriteBytes(uint32_t addr, uint8_t *buf, uint32_t n)
{
    /*
     * Flash写入原理：
     *   1. Flash只能将1写为0，不能将0写为1
     *   2. 要修改数据，必须先擦除整个扇区（擦除后全0xFF）
     *   3. 擦除最小单位是扇区(4KB)，写入最小单位是页(256字节)
     *
     * "读-改-擦-写"策略（按扇区处理）：
     *   1. 读出目标地址所在的整个扇区到sector_buffer
     *   2. 在sector_buffer中修改对应位置的数据
     *   3. 擦除该扇区
     *   4. 将sector_buffer按页写回Flash（每页地址 = 扇区基址 + 页号*256）
     *   5. 如果数据跨多个扇区，循环处理
     */

    if (w25qxx_info.type == W25QXX_TYPE_UNKNOWN) return -1;
    if (addr > w25qxx_info.max_addr) return -1;

    uint32_t max_n = w25qxx_info.total_size - addr;
    if (n > max_n) n = max_n;

    uint32_t writed = 0;   /* 已写入总字节数 */

    while (writed < n)
    {
        uint32_t cur_addr    = addr + writed;                    /* 当前处理地址 */
        uint32_t sector_base = cur_addr & ~(w25qxx_info.sector_size - 1);  /* 扇区起始 */
        uint32_t offset      = cur_addr % w25qxx_info.sector_size;          /* 扇区内偏移 */

        /* 本次在该扇区中写入的字节数：不超过扇区剩余空间和剩余数据 */
        uint32_t chunk = w25qxx_info.sector_size - offset;
        if (chunk > (n - writed)) chunk = n - writed;

        /* ---- 1. 读出整个扇区 ---- */
        if (W25QXX_ReadBytes(sector_base, sector_buffer, w25qxx_info.sector_size)
            != w25qxx_info.sector_size)
        {
            UART1_PRINTF("[W25QXX] WriteBytes: read sector fail\r\n");
            return -1;
        }

        /* ---- 2. 修改缓冲区中对应位置 ---- */
        memcpy(&sector_buffer[offset], &buf[writed], chunk);

        /* ---- 3. 擦除扇区 ---- */
        W25QXX_SectorErase(sector_base);

        /* ---- 4. 按页写回整个扇区（一个扇区=16页） ---- */
        uint16_t page_count = w25qxx_info.sector_size / w25qxx_info.page_size;
        for (uint16_t p = 0; p < page_count; p++)
        {
            /* 【关键修复】页地址 = 扇区基址 + 页号 * 页大小，之前误传了页号 */
            uint32_t page_addr = sector_base + p * w25qxx_info.page_size;
            uint32_t pw = W25QXX_PageWrite(page_addr,
                                            &sector_buffer[p * w25qxx_info.page_size],
                                            w25qxx_info.page_size);
            if (pw != w25qxx_info.page_size)
            {
                UART1_PRINTF("[W25QXX] WriteBytes: page write fail at page %u\r\n", p);
                return -1;
            }
        }

        writed += chunk;
    }

    return (int32_t)writed;
}

/* ============================================================================
 * 信息获取
 * ========================================================================== */

const W25QXX_Info_t *W25QXX_GetInfo(void)
{
    return &w25qxx_info;
}

/* ============================================================================
 * RTOS 测试任务
 * ========================================================================== */

void StartW25QXXTestTask(void *argument)
{
    uint8_t man_id, dev_id;
    uint8_t wbuf[128];
    uint8_t rbuf[128];
    uint8_t pass = 1;

    UART1_PRINTF("==== W25QXX Test Task Start ====\r\n");

    /* ---- 1. 初始化（自动识别芯片） ---- */
    if (!W25QXX_Init())
    {
        UART1_PRINTF("[FAIL] Init failed, check hardware!\r\n");
        for (;;) osDelay(1000);
    }
    // osDelay(50);
    HAL_Delay(50);
    const W25QXX_Info_t *info = W25QXX_GetInfo();
    UART1_PRINTF("Chip: %s, %luMB, max_addr=0x%06lX\r\n",
                 info->name, info->total_size / (1024 * 1024), info->max_addr);

    /* ---- 2. 读ID验证 ---- */
    W25QXX_ReadID(&man_id, &dev_id);
    UART1_PRINTF("Manufacturer ID: 0x%02X (expect 0xEF)\r\n", man_id);
    UART1_PRINTF("Device ID:       0x%02X (expect 0x%02X)\r\n", dev_id, info->device_id);
    UART1_PRINTF("JEDEC ID:        0x%06lX\r\n", info->jedec_id);

    if (man_id != 0xEF || dev_id != info->device_id)
    {
        UART1_PRINTF("[FAIL] ID mismatch\r\n");
        pass = 0;
    }
    else
    {
        UART1_PRINTF("[OK] ID verification passed\r\n");
    }

    /* ---- 3. 擦除测试扇区（扇区1，地址0x001000） ---- */
    UART1_PRINTF("Erasing sector 1 (0x001000)...\r\n");
    W25QXX_SectorErase(0x001000);
    UART1_PRINTF("[OK] Sector erase done\r\n");

    /* ---- 4. 普通写入读取测试（64字节，不跨页） ---- */
    for (uint8_t i = 0; i < 64; i++) wbuf[i] = i * 2 + 1;
    int32_t wn = W25QXX_WriteBytes(0x001000, wbuf, 64);
    UART1_PRINTF("Normal write: %ld bytes at 0x1000\r\n", wn);

    memset(rbuf, 0, sizeof(rbuf));
    W25QXX_ReadBytes(0x001000, rbuf, 64);
    uint8_t ok = 1;
    for (uint8_t i = 0; i < 64; i++)
    {
        if (wbuf[i] != rbuf[i])
        {
            UART1_PRINTF("  Mismatch at byte %u: w=0x%02X r=0x%02X\r\n", i, wbuf[i], rbuf[i]);
            ok = 0;
            break;
        }
    }
    UART1_PRINTF("%s\r\n", ok ? "[OK] Normal write/read passed" : "[FAIL] Normal write/read");
    if (!ok) pass = 0;

    /* ---- 5. 跨页写入测试（页内偏移200，写100字节，跨越页边界） ---- */
    UART1_PRINTF("Cross-page write test (0x10C8, 100 bytes)...\r\n");
    for (uint8_t i = 0; i < 100; i++) wbuf[i] = (uint8_t)(0xB0 + i);
    W25QXX_WriteBytes(0x0010C8, wbuf, 100);  /* 0x10C8 = 页内偏移200，写100字节会跨到下一页 */
    memset(rbuf, 0, sizeof(rbuf));
    W25QXX_ReadBytes(0x0010C8, rbuf, 100);
    ok = 1;
    for (uint8_t i = 0; i < 100; i++)
    {
        if (wbuf[i] != rbuf[i])
        {
            UART1_PRINTF("  Mismatch at byte %u: w=0x%02X r=0x%02X\r\n", i, wbuf[i], rbuf[i]);
            ok = 0;
            break;
        }
    }
    UART1_PRINTF("%s\r\n", ok ? "[OK] Cross-page write passed" : "[FAIL] Cross-page write");
    if (!ok) pass = 0;

    /* ---- 6. 跨扇区写入测试（从扇区1末尾写，跨越到扇区2） ---- */
    UART1_PRINTF("Cross-sector write test (0x1FF0, 64 bytes)...\r\n");
    for (uint8_t i = 0; i < 64; i++) wbuf[i] = (uint8_t)(0xC0 + i);
    W25QXX_WriteBytes(0x001FF0, wbuf, 64);  /* 0x1FF0距扇区末尾仅16字节，会跨到扇区2(0x2000) */
    memset(rbuf, 0, sizeof(rbuf));
    W25QXX_ReadBytes(0x001FF0, rbuf, 64);
    ok = 1;
    for (uint8_t i = 0; i < 64; i++)
    {
        if (wbuf[i] != rbuf[i])
        {
            UART1_PRINTF("  Mismatch at byte %u: w=0x%02X r=0x%02X\r\n", i, wbuf[i], rbuf[i]);
            ok = 0;
            break;
        }
    }
    UART1_PRINTF("%s\r\n", ok ? "[OK] Cross-sector write passed" : "[FAIL] Cross-sector write");
    if (!ok) pass = 0;

    UART1_PRINTF("==== W25QXX Test Task %s ====\r\n\r\n", pass ? "PASSED" : "FAILED");

    /* 测试完成，循环等待 */
    // for (;;)
    // {
    //     osDelay(1000);
    // }

    /*删除任务*/
    osThreadTerminate(NULL);
}
