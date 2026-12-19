/**
  * 数据存储格式：
  * 纵向8点，高位在下，先从左到右，再从上到下
  * 每一个Bit对应一个像素点
  * 
  *      B0 B0                  B0 B0
  *      B1 B1                  B1 B1
  *      B2 B2                  B2 B2
  *      B3 B3  ------------->  B3 B3 --
  *      B4 B4                  B4 B4  |
  *      B5 B5                  B5 B5  |
  *      B6 B6                  B6 B6  |
  *      B7 B7                  B7 B7  |
  *                                    |
  *  -----------------------------------
  *  |   
  *  |   B0 B0                  B0 B0
  *  |   B1 B1                  B1 B1
  *  |   B2 B2                  B2 B2
  *  --> B3 B3  ------------->  B3 B3
  *      B4 B4                  B4 B4
  *      B5 B5                  B5 B5
  *      B6 B6                  B6 B6
  *      B7 B7                  B7 B7
  * 
  * 坐标轴定义：
  * 左上角为(0, 0)点
  * 横向向右为X轴，取值范围：0~127
  * 纵向向下为Y轴，取值范围：0~63
  * 
  *       0             X轴           127 
  *      .------------------------------->
  *    0 |
  *      |
  *      |
  *      |
  *  Y轴 |
  *      |
  *      |
  *      |
  *   63 |
  *      v
  * 
  */

/**
  ******************************************************************************
  * @file    OLED.c
  * @brief   0.96寸 SSD1306 OLED 驱动（软件I2C + 显存缓冲 + RTOS自动刷新）
  *          硬件平台：STM32F103RCT6，SCL=PB6，SDA=PB7，128x64分辨率
  *          设计思路：所有显示函数只写显存缓冲区，由独立RTOS任务周期性刷新到硬件
  ******************************************************************************
  */

#include "stm32f1xx_hal.h"
#include "OLED.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdarg.h>

/* ============================================================================
 * 显存缓冲区说明
 * ----------------------------------------------------------------------------
 * SSD1306 采用页寻址模式，整个屏幕分为 8 页（Page0~Page7），每页 128 列。
 * 每个字节对应一列中纵向的 8 个像素：Bit0 在最上方，Bit7 在最下方。
 * 因此 OLED_DisplayBuf[页号][列号] 即可定位到任意 8x1 像素条。
 * 坐标原点在屏幕左上角，X 向右递增(0~127)，Y 向下递增(0~63)。
 * ========================================================================== */
uint8_t OLED_DisplayBuf[8][128];

/* ============================================================================
 * RTOS 互斥锁
 * ----------------------------------------------------------------------------
 * 保护 OLED_DisplayBuf：刷新任务读显存、业务任务写显存可能同时发生，
 * 必须用互斥锁保证同一时刻只有一方操作显存，避免画面撕裂/花屏。
 * ========================================================================== */
osMutexId_t oledMutexHandle;
const osMutexAttr_t oledMutex_attr = {
    .name      = "oledMutex",
    .attr_bits = 0U,
    .cb_mem    = NULL,
    .cb_size   = 0U
};

/* ============================================================================
 * 第一部分：底层 GPIO 软件 I2C
 * ========================================================================== */

/**
  * @brief  写 SCL 引脚电平
  * @param  BitValue: 0=低电平, 1=高电平
  * @retval 无
  * @note   SCL 接 PB6
  */
static void OLED_W_SCL(uint8_t BitValue)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, (GPIO_PinState)BitValue);
}

/**
  * @brief  写 SDA 引脚电平
  * @param  BitValue: 0=低电平, 1=高电平
  * @retval 无
  * @note   SDA 接 PB7
  */
static void OLED_W_SDA(uint8_t BitValue)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, (GPIO_PinState)BitValue);
}

/**
  * @brief  初始化 OLED 所用的 GPIO（PB6/PB7 软件I2C）
  * @retval 无
  * @note   配置为开漏输出+内部上拉，这是 I2C 总线的标准配置：
  *         开漏输出允许多个设备共用总线不冲突，上拉电阻保证空闲时为高电平。
  *         软件I2C不依赖硬件I2C外设，引脚可自由选择。
  */
static void OLED_GPIO_Init(void)
{
    /* 使能 GPIOB 时钟 */
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_Init = {0};
    GPIO_Init.Mode  = GPIO_MODE_OUTPUT_OD;   /* 开漏输出 */
    GPIO_Init.Pull  = GPIO_PULLUP;           /* 内部上拉 */
    GPIO_Init.Speed = GPIO_SPEED_FREQ_HIGH;  /* 高速 */

    /* 初始化 SCL (PB6) */
    GPIO_Init.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOB, &GPIO_Init);

    /* 初始化 SDA (PB7) */
    GPIO_Init.Pin = GPIO_PIN_7;
    HAL_GPIO_Init(GPIOB, &GPIO_Init);

    /* 总线空闲状态：SCL和SDA均为高电平 */
    OLED_W_SCL(1);
    OLED_W_SDA(1);
}

/* ============================================================================
 * 第二部分：软件 I2C 协议层
 * ========================================================================== */

/**
  * @brief  产生 I2C 起始信号
  * @retval 无
  * @note   起始条件：SCL为高电平时，SDA由高变低（下降沿）
  *         时序：SDA=1 -> SCL=1 -> SDA=0 -> SCL=0
  */
static void OLED_I2C_Start(void)
{
    OLED_W_SDA(1);   /* 先确保SDA为高 */
    OLED_W_SCL(1);   /* SCL拉高 */
    OLED_W_SDA(0);   /* SDA拉低，产生下降沿 = 起始信号 */
    OLED_W_SCL(0);   /* SCL拉低，准备发送数据 */
}

/**
  * @brief  产生 I2C 停止信号
  * @retval 无
  * @note   停止条件：SCL为高电平时，SDA由低变高（上升沿）
  *         时序：SDA=0 -> SCL=1 -> SDA=1
  */
static void OLED_I2C_Stop(void)
{
    OLED_W_SDA(0);   /* 先确保SDA为低 */
    OLED_W_SCL(1);   /* SCL拉高 */
    OLED_W_SDA(1);   /* SDA拉高，产生上升沿 = 停止信号 */
}

/**
  * @brief  通过软件I2C发送一个字节（8位数据 + 1位ACK）
  * @param  Byte: 要发送的字节数据
  * @retval 无
  * @note   I2C数据在SCL低电平时改变，SCL高电平时被从机采样。
  *         MSB先发（高位在前）。第9个时钟周期用于ACK，主机不读取ACK直接忽略。
  */
static void OLED_I2C_SendByte(uint8_t Byte)
{
    /* 逐位发送8个数据位，从最高位(bit7)到最低位(bit0) */
    for (uint8_t i = 0; i < 8; i++)
    {
        /* 取出当前位：0x80>>i 依次为 0x80,0x40,0x20,...0x01
           !! 双重取反将非零值转为1，零值转为0 */
        OLED_W_SDA(!!(Byte & (0x80 >> i)));
        OLED_W_SCL(1);   /* SCL拉高，从机采样数据 */
        OLED_W_SCL(0);   /* SCL拉低，准备下一位 */
    }

    /* 第9个时钟：ACK位。OLED写操作中主机不关心从机应答，直接跳过 */
    OLED_W_SCL(1);
    OLED_W_SCL(0);
}

/**
  * @brief  向 OLED 发送一条命令
  * @param  Command: 命令字节（参考SSD1306数据手册命令集）
  * @retval 无
  * @note   I2C帧格式：起始 -> 从机地址(0x78) -> 控制字节(0x00=命令) -> 命令数据 -> 停止
  *         控制字节0x00表示后续字节是命令，0x40表示后续字节是显存数据。
  */
static void OLED_WriteCommand(uint8_t Command)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(0x78);   /* SSD1306 从机写地址（SA0=0时为0x78） */
    OLED_I2C_SendByte(0x00);   /* 控制字节：0x00 表示后面跟的是命令 */
    OLED_I2C_SendByte(Command);/* 命令内容 */
    OLED_I2C_Stop();
}

/**
  * @brief  向 OLED 连续发送多个数据字节（写入显存）
  * @param  Data:  指向数据缓冲区的指针
  * @param  Count: 要发送的字节数（最大255）
  * @retval 无
  * @note   I2C帧格式：起始 -> 从机地址(0x78) -> 控制字节(0x40=数据) -> N个数据字节 -> 停止
  *         控制字节0x40表示后续所有字节都是显存数据，SSD1306会自动递增列地址。
  */
static void OLED_WriteData(uint8_t *Data, uint8_t Count)
{
    OLED_I2C_Start();
    OLED_I2C_SendByte(0x78);   /* 从机写地址 */
    OLED_I2C_SendByte(0x40);   /* 控制字节：0x40 表示后面跟的是显存数据 */

    /* 连续发送Count个字节，SSD1306内部列地址自动递增 */
    for (uint8_t i = 0; i < Count; i++)
    {
        OLED_I2C_SendByte(Data[i]);
    }

    OLED_I2C_Stop();
}

/* ============================================================================
 * 第三部分：OLED 硬件初始化
 * ============================================================================ */

/**
  * @brief  OLED 硬件初始化（GPIO + SSD1306寄存器配置）
  * @retval 无
  * @note   初始化流程严格按照SSD1306数据手册推荐顺序：
  *         1. 关闭显示(0xAE)
  *         2. 配置时钟分频、复用率、偏移、起始行
  *         3. 配置电荷泵（必须开启，否则屏幕不亮）
  *         4. 配置COM引脚、对比度、预充电、VCOMH
  *         5. 开启显示(0xAF)
  *         调用此函数后屏幕为全黑，需调用OLED_Clear()清显存再OLED_Update()刷新。
  */
void OLED_Init(void)
{
    /* 第一步：初始化GPIO */
    OLED_GPIO_Init();

    /* 第二步：关闭显示，配置过程中保持关闭避免闪烁 */
    OLED_WriteCommand(0xAE);

    /* 第三步：配置显示时钟分频/振荡器频率
       0xD5为命令，0x80为默认值（分频比1，振荡器频率中间值） */
    OLED_WriteCommand(0xD5);
    OLED_WriteCommand(0x80);

    /* 第四步：配置多路复用率（MUX Ratio）
       0xA8为命令，0x3F对应64行复用（1/64 duty），适配128x64屏幕 */
    OLED_WriteCommand(0xA8);
    OLED_WriteCommand(0x3F);

    /* 第五步：配置显示偏移（Display Offset）
       0xD3为命令，0x00表示无偏移 */
    OLED_WriteCommand(0xD3);
    OLED_WriteCommand(0x00);

    /* 第六步：设置显示起始行（0x40~0x7F对应行0~63）
       0x40表示从第0行开始显示 */
    OLED_WriteCommand(0x40);

    /* 第七步：段重映射（Segment Re-map）
       0xA1：列地址127映射到SEG0，即左右方向正常（不翻转）
       若屏幕左右颠倒，改为0xA0 */
    OLED_WriteCommand(0xA1);

    /* 第八步：COM输出扫描方向
       0xC8：从COM[N-1]到COM0扫描，即上下方向正常（不翻转）
       若屏幕上下颠倒，改为0xC0 */
    OLED_WriteCommand(0xC8);

    /* 第九步：配置COM引脚硬件配置
       0xDA为命令，0x12表示Alternative COM引脚配置+禁用Left/Right Remap
       这是128x64屏幕的标准配置 */
    OLED_WriteCommand(0xDA);
    OLED_WriteCommand(0x12);

    /* 第十步：设置对比度（Contrast Control）
       0x81为命令，0xCF为对比度值（0x00最暗，0xFF最亮） */
    OLED_WriteCommand(0x81);
    OLED_WriteCommand(0xCF);

    /* 第十一步：设置预充电周期（Pre-charge Period）
       0xD9为命令，0xF1表示相位1=1个DCLK，相位2=15个DCLK */
    OLED_WriteCommand(0xD9);
    OLED_WriteCommand(0xF1);

    /* 第十二步：设置VCOMH电平
       0xDB为命令，0x30对应VCOMH = 0.83 x VCC（标准值） */
    OLED_WriteCommand(0xDB);
    OLED_WriteCommand(0x30);

    /* 第十三步：全局显示开启（0xA4=跟随显存内容，0xA5=全屏点亮） */
    OLED_WriteCommand(0xA4);

    /* 第十四步：设置正常显示模式（0xA6=正常，0xA7=反色） */
    OLED_WriteCommand(0xA6);

    /* 第十五步：开启电荷泵（Charge Pump）—— 必须开启，否则OLED无电压不亮
       0x8D为命令，0x14表示使能电荷泵 */
    OLED_WriteCommand(0x8D);
    OLED_WriteCommand(0x14);

    /* 第十六步：开启显示（0xAF=开，0xAE=关） */
    OLED_WriteCommand(0xAF);
}

/**
  * @brief  设置 SSD1306 的显存写入光标位置
  * @param  Page: 页地址，范围 0~7（对应屏幕纵向 0~7, 8~15, ..., 56~63）
  * @param  X:    列地址，范围 0~127
  * @retval 无
  * @note   页寻址模式下，设置页地址和列地址后，后续写入的数据会从该位置开始，
  *         列地址自动递增，页地址在列地址溢出后不会自动切换（需手动设置下一页）。
  */
static void OLED_SetCursor(uint8_t Page, uint8_t X)
{
    /* 设置页地址：0xB0~0xB7 对应 Page0~Page7 */
    OLED_WriteCommand(0xB0 | Page);

    /* 设置列地址高4位：0x10~0x1F */
    OLED_WriteCommand(0x10 | ((X & 0xF0) >> 4));

    /* 设置列地址低4位：0x00~0x0F */
    OLED_WriteCommand(0x00 | (X & 0x0F));
}

/* ============================================================================
 * 第四部分：工具函数（内部使用）
 * ============================================================================ */

/**
  * @brief  计算 X 的 Y 次方（整数幂）
  * @param  X: 底数
  * @param  Y: 指数
  * @retval X^Y 的结果
  * @note   用于数字显示时按位提取，如 OLED_Pow(10, 3) = 1000。
  *         不做溢出检查，调用方需保证结果在uint32_t范围内。
  */
static uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
    uint32_t Result = 1;
    while (Y--)
    {
        Result *= X;
    }
    return Result;
}

/**
  * @brief  射线法判断点是否在多边形内部（W. Randolph Franklin 经典算法）
  * @param  nvert: 多边形顶点数量
  * @param  vertx: 顶点X坐标数组
  * @param  verty: 顶点Y坐标数组
  * @param  testx: 待测点X坐标
  * @param  testy: 待测点Y坐标
  * @retval 1=点在多边形内, 0=点在多边形外
  * @note   原理：从待测点向右发射一条射线，统计与多边形边的交点数，
  *         奇数则在内部，偶数则在外部。算法简洁高效，O(n)复杂度。
  *         用于填充三角形时遍历包围盒内每个像素判断是否在三角形内。
  */
static uint8_t OLED_pnpoly(uint8_t nvert, int16_t *vertx, int16_t *verty,
                           int16_t testx, int16_t testy)
{
    int16_t i, j, c = 0;
    /* i从0开始，j始终是i的前一个顶点（形成环形边） */
    for (i = 0, j = nvert - 1; i < nvert; j = i++)
    {
        /* 判断射线是否与边(j->i)相交：
           1. 边的两个端点Y坐标分别在testy两侧
           2. 交点的X坐标大于testx（射线向右） */
        if (((verty[i] > testy) != (verty[j] > testy)) &&
            (testx < (vertx[j] - vertx[i]) * (testy - verty[i]) /
                     (verty[j] - verty[i]) + vertx[i]))
        {
            c = !c;   /* 交点数奇偶翻转 */
        }
    }
    return c;
}

/**
  * @brief  判断点(相对圆心)是否在指定角度范围内
  * @param  X:          点相对圆心的X偏移
  * @param  Y:          点相对圆心的Y偏移
  * @param  StartAngle: 起始角度，范围 -180~180
  * @param  EndAngle:   结束角度，范围 -180~180
  * @retval 1=在角度范围内, 0=不在范围内
  * @note   角度定义：水平向右为0度，顺时针为正方向。
  *         用atan2计算点的极角，再与起止角度比较。
  *         当StartAngle > EndAngle时，范围跨越180/-180分界线，用"或"逻辑判断。
  *         用于OLED_DrawArc绘制圆弧/扇形时筛选圆周上的点。
  */
static uint8_t OLED_IsInAngle(int16_t X, int16_t Y,
                              int16_t StartAngle, int16_t EndAngle)
{
    /* atan2(Y,X)返回弧度值(-PI~PI)，转换为角度(-180~180) */
    int16_t PointAngle = (int16_t)(atan2(Y, X) / 3.14 * 180);

    if (StartAngle < EndAngle)
    {
        /* 普通范围：起始角 < 结束角，点角在两者之间即可 */
        return (PointAngle >= StartAngle && PointAngle <= EndAngle);
    }
    else
    {
        /* 跨越180度分界线：如 Start=120, End=-120，范围是120~180 或 -180~-120 */
        return (PointAngle >= StartAngle || PointAngle <= EndAngle);
    }
}

/* ============================================================================
 * 第五部分：刷新函数（将显存写入硬件）
 * ============================================================================ */

/**
  * @brief  将整个显存缓冲区刷新到 OLED 屏幕（全屏刷新）
  * @retval 无
  * @note   逐页写入：每页128字节，共8页=1024字节。
  *         每次先设置光标到该页第0列，再连续发送128个数据字节。
  *         软件I2C速度有限，全屏刷新约需几毫秒，建议刷新周期不小于20ms。
  */
void OLED_Update(void)
{
    for (uint8_t j = 0; j < 8; j++)
    {
        OLED_SetCursor(j, 0);              /* 定位到第j页第0列 */
        OLED_WriteData(OLED_DisplayBuf[j], 128);  /* 写入该页全部128列 */
    }
}

/**
  * @brief  刷新指定矩形区域到 OLED 屏幕（局部刷新）
  * @param  X:      区域左上角X坐标，范围 0~127
  * @param  Y:      区域左上角Y坐标，范围 0~63
  * @param  Width:  区域宽度，范围 0~128
  * @param  Height: 区域高度，范围 0~64
  * @retval 无
  * @note   页寻址模式下最小刷新单位是"整列的整页"（8像素高），
  *         因此实际刷新范围会按页对齐向上取整。
  *         超出屏幕边界的部分会自动裁剪。
  *         局部刷新比全屏刷新快，适合只更新小区域的场景。
  */
void OLED_UpdateArea(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height)
{
    /* 参数边界检查 */
    if (X > 127) return;
    if (Y > 63)  return;

    /* 裁剪超出屏幕的宽高 */
    if (X + Width  > 128) Width  = 128 - X;
    if (Y + Height > 64)  Height = 64  - Y;

    /* 按页刷新：从Y所在页到(Y+Height)所在页
       (Y + Height - 1) / 8 + 1 计算需要刷新的最后一页（向上取整） */
    for (uint8_t j = Y / 8; j < (Y + Height - 1) / 8 + 1; j++)
    {
        OLED_SetCursor(j, X);                    /* 定位到该页第X列 */
        OLED_WriteData(&OLED_DisplayBuf[j][X], Width);  /* 写入Width个字节 */
    }
}

/* ============================================================================
 * 第六部分：显存清除 / 反色操作
 * ============================================================================ */

/**
  * @brief  清空整个显存缓冲区（全部写0，即像素全灭）
  * @retval 无
  * @note   用memset一次性清零1024字节，比双重循环效率高。
  *         清显存后需调用OLED_Update()才会在屏幕上生效（或由刷新任务自动刷新）。
  */
void OLED_Clear(void)
{
    memset(OLED_DisplayBuf, 0x00, sizeof(OLED_DisplayBuf));
}

/**
  * @brief  清空指定矩形区域的显存（区域内像素全部写0）
  * @param  X:      区域左上角X坐标，范围 0~127
  * @param  Y:      区域左上角Y坐标，范围 0~63
  * @param  Width:  区域宽度，范围 0~128
  * @param  Height: 区域高度，范围 0~64
  * @retval 无
  * @note   逐像素操作：对区域内每个(X,Y)，将对应字节的对应Bit清零。
  *         OLED_DisplayBuf[Y/8][X] 中的第 (Y%8) 位即为该像素。
  *         用 &= ~(1<<bit) 清零特定位，不影响同字节内其他像素。
  */
void OLED_ClearArea(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height)
{
    if (X > 127) return;
    if (Y > 63)  return;
    if (X + Width  > 128) Width  = 128 - X;
    if (Y + Height > 64)  Height = 64  - Y;

    for (uint8_t j = Y; j < Y + Height; j++)
    {
        for (uint8_t i = X; i < X + Width; i++)
        {
            /* 清零第(j%8)位：~(0x01 << (j%8)) 生成掩码，&= 后该位为0其余不变 */
            OLED_DisplayBuf[j / 8][i] &= ~(0x01 << (j % 8));
        }
    }
}

/**
  * @brief  对整个显存进行反色（0变1，1变0）
  * @retval 无
  * @note   逐字节异或0xFF，每个Bit翻转。
  *         反色后原来亮的像素变暗，暗的变亮。
  */
void OLED_Reverse(void)
{
    for (uint8_t j = 0; j < 8; j++)
    {
        for (uint8_t i = 0; i < 128; i++)
        {
            OLED_DisplayBuf[j][i] ^= 0xFF;
        }
    }
}

/**
  * @brief  对指定矩形区域的显存进行反色
  * @param  X:      区域左上角X坐标，范围 0~127
  * @param  Y:      区域左上角Y坐标，范围 0~63
  * @param  Width:  区域宽度，范围 0~128
  * @param  Height: 区域高度，范围 0~64
  * @retval 无
  * @note   逐像素翻转区域内的Bit，用 ^= (1<<bit) 实现。
  */
void OLED_ReverseArea(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height)
{
    if (X > 127) return;
    if (Y > 63)  return;
    if (X + Width  > 128) Width  = 128 - X;
    if (Y + Height > 64)  Height = 64  - Y;

    for (uint8_t j = Y; j < Y + Height; j++)
    {
        for (uint8_t i = X; i < X + Width; i++)
        {
            /* 翻转第(j%8)位：^= 异或操作，1变0，0变1 */
            OLED_DisplayBuf[j / 8][i] ^= (0x01 << (j % 8));
        }
    }
}

/* ============================================================================
 * 第七部分：文本显示函数
 * ============================================================================ */

/**
  * @brief  在指定位置显示一个 ASCII 字符
  * @param  X:        字符左上角X坐标，范围 0~127
  * @param  Y:        字符左上角Y坐标，范围 0~63
  * @param  Char:     要显示的ASCII字符（空格' '到波浪号'~'）
  * @param  FontSize: 字体大小，OLED_8X16(8x16) 或 OLED_6X8(6x8)
  * @retval 无
  * @note   字符字模存储在OLED_Data.c的OLED_F8x16/OLED_F6x8数组中，
  *         索引 = ASCII码 - ' '(空格)，空格是第一个可打印字符(ASCII 32)。
  *         内部调用OLED_ShowImage将字模作为图片写入显存。
  */
void OLED_ShowChar(uint8_t X, uint8_t Y, char Char, uint8_t FontSize)
{
    if (FontSize == OLED_8X16)
    {
        /* 8x16字体：每个字符16字节，索引从空格开始 */
        OLED_ShowImage(X, Y, 8, 16, OLED_F8x16[(uint8_t)Char - ' ']);
    }
    else if (FontSize == OLED_6X8)
    {
        /* 6x8字体：每个字符6字节 */
        OLED_ShowImage(X, Y, 6, 8, OLED_F6x8[(uint8_t)Char - ' ']);
    }
}

/**
  * @brief  在指定位置显示一个字符串
  * @param  X:        字符串左上角X坐标
  * @param  Y:        字符串左上角Y坐标
  * @param  String:   以'\0'结尾的字符串指针
  * @param  FontSize: 字体大小，OLED_8X16 或 OLED_6X8
  * @retval 无
  * @note   逐字符显示，每个字符横向偏移 FontSize 个像素。
  *         8x16字体每个字符占8像素宽，6x8字体占6像素宽。
  *         字符串超出屏幕宽度的部分会被OLED_ShowImage的边界检查裁剪。
  */
void OLED_ShowString(uint8_t X, uint8_t Y, char *String, uint8_t FontSize)
{
    for (uint8_t i = 0; String[i] != '\0'; i++)
    {
        /* 第i个字符的X坐标 = 起始X + i * 字体宽度 */
        OLED_ShowChar(X + i * FontSize, Y, String[i], FontSize);
    }
}

/**
  * @brief  在指定位置显示一个无符号十进制整数
  * @param  X:        数字左上角X坐标
  * @param  Y:        数字左上角Y坐标
  * @param  Number:   要显示的无符号整数，范围 0~4294967295
  * @param  Length:   显示位数，范围 0~10（不足前面补空格，超出截断高位）
  * @param  FontSize: 字体大小
  * @retval 无
  * @note   按位提取：Number / 10^(Length-i-1) % 10 得到第i位数字。
  *         例如Number=1234, Length=5：依次得到 0,1,2,3,4（前面补0）。
  *         数字+'0'将数值转为对应ASCII字符。
  */
void OLED_ShowNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    for (uint8_t i = 0; i < Length; i++)
    {
        /* 提取第i位：先除以10的(Length-i-1)次方去掉低位，再%10取当前位 */
        OLED_ShowChar(X + i * FontSize, Y,
                      Number / OLED_Pow(10, Length - i - 1) % 10 + '0', FontSize);
    }
}

/**
  * @brief  在指定位置显示一个有符号十进制整数（带正负号）
  * @param  X:        数字左上角X坐标
  * @param  Y:        数字左上角Y坐标
  * @param  Number:   要显示的有符号整数，范围 -2147483648~2147483647
  * @param  Length:   数字部分位数（不含符号位），范围 0~10
  * @param  FontSize: 字体大小
  * @retval 无
  * @note   第一位显示符号'+'或'-'，后续Length位显示绝对值。
  *         【修复】原代码 Number1 = -Number 在 Number=INT32_MIN(-2147483648) 时
  *         会溢出（int32_t无法表示+2147483648）。修复方法：先转为int64_t再取反，
  *         然后转为uint32_t，保证INT32_MIN也能正确显示。
  */
void OLED_ShowSignedNum(uint8_t X, uint8_t Y, int32_t Number, uint8_t Length, uint8_t FontSize)
{
    uint32_t Number1;

    if (Number >= 0)
    {
        OLED_ShowChar(X, Y, '+', FontSize);          /* 非负数显示'+' */
        Number1 = (uint32_t)Number;                   /* 直接转无符号 */
    }
    else
    {
        OLED_ShowChar(X, Y, '-', FontSize);          /* 负数显示'-' */
        /* 安全取绝对值：先扩到64位取反，再截断为32位无符号
           避免 INT32_MIN 取反溢出 */
        Number1 = (uint32_t)(-(int64_t)Number);
    }

    /* 显示绝对值的每一位，X偏移(i+1)*FontSize因为第0位是符号 */
    for (uint8_t i = 0; i < Length; i++)
    {
        OLED_ShowChar(X + (i + 1) * FontSize, Y,
                      Number1 / OLED_Pow(10, Length - i - 1) % 10 + '0', FontSize);
    }
}

/**
  * @brief  在指定位置显示一个十六进制数（大写）
  * @param  X:        数字左上角X坐标
  * @param  Y:        数字左上角Y坐标
  * @param  Number:   要显示的无符号整数
  * @param  Length:   显示位数（十六进制位），范围 0~8
  * @param  FontSize: 字体大小
  * @retval 无
  * @note   按位提取：Number / 16^(Length-i-1) % 16。
  *         0~9直接+'0'，10~15转为'A'~'F'（-10+'A'）。
  */
void OLED_ShowHexNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    for (uint8_t i = 0; i < Length; i++)
    {
        /* 提取第i位十六进制数字（0~15） */
        uint8_t SingleNumber = Number / OLED_Pow(16, Length - i - 1) % 16;

        if (SingleNumber < 10)
        {
            /* 0~9：转字符'0'~'9' */
            OLED_ShowChar(X + i * FontSize, Y, SingleNumber + '0', FontSize);
        }
        else
        {
            /* 10~15：转字符'A'~'F' */
            OLED_ShowChar(X + i * FontSize, Y, SingleNumber - 10 + 'A', FontSize);
        }
    }
}

/**
  * @brief  在指定位置显示一个二进制数
  * @param  X:        数字左上角X坐标
  * @param  Y:        数字左上角Y坐标
  * @param  Number:   要显示的无符号整数
  * @param  Length:   显示位数（二进制位），范围 0~32
  * @param  FontSize: 字体大小
  * @retval 无
  * @note   按位提取：Number / 2^(Length-i-1) % 2，结果只能是0或1。
  */
void OLED_ShowBinNum(uint8_t X, uint8_t Y, uint32_t Number, uint8_t Length, uint8_t FontSize)
{
    for (uint8_t i = 0; i < Length; i++)
    {
        /* 提取第i位二进制数字 */
        OLED_ShowChar(X + i * FontSize, Y,
                      Number / OLED_Pow(2, Length - i - 1) % 2 + '0', FontSize);
    }
}

/**
  * @brief  在指定位置显示一个浮点数（带正负号、整数部分、小数点、小数部分）
  * @param  X:         数字左上角X坐标
  * @param  Y:         数字左上角Y坐标
  * @param  Number:    要显示的浮点数
  * @param  IntLength: 整数部分位数（不含符号），范围 0~10
  * @param  FraLength: 小数部分位数，范围 0~9（受float精度限制）
  * @param  FontSize:  字体大小
  * @retval 无
  * @note   显示格式：[符号][整数部分].[小数部分]
  *         整数部分用(uint32_t)Number截断取整。
  *         小数部分 = (Number - 整数部分) * 10^FraLength，再取整。
  *         浮点数精度有限，FraLength过大时末位可能不准确。
  */
void OLED_ShowFloatNum(uint8_t X, uint8_t Y, double Number,
                       uint8_t IntLength, uint8_t FraLength, uint8_t FontSize)
{
    if (Number >= 0)
    {
        OLED_ShowChar(X, Y, '+', FontSize);   /* 非负显示'+' */
    }
    else
    {
        OLED_ShowChar(X, Y, '-', FontSize);   /* 负数显示'-' */
        Number = -Number;                      /* 取绝对值 */
    }

    /* 显示整数部分：X偏移FontSize因为第0位是符号 */
    OLED_ShowNum(X + FontSize, Y, (uint32_t)Number, IntLength, FontSize);

    /* 显示小数点：位置在符号+整数部分之后 */
    OLED_ShowChar(X + (IntLength + 1) * FontSize, Y, '.', FontSize);

    /* 分离小数部分：减去整数部分，保留纯小数 */
    double frac = Number - (uint32_t)Number;

    /* 小数部分放大10^FraLength倍后取整，再显示FraLength位 */
    uint32_t Temp = OLED_Pow(10, FraLength);
    OLED_ShowNum(X + (IntLength + 2) * FontSize, Y,
                 (uint32_t)(frac * Temp) % Temp, FraLength, FontSize);
}

/**
  * @brief  在指定位置显示汉字字符串（GB2312编码）
  * @param  X:       汉字左上角X坐标
  * @param  Y:       汉字左上角Y坐标
  * @param  Chinese: 汉字字符串指针（GB2312编码，每个汉字2字节）
  * @retval 无
  * @note   字模存储在OLED_Data.c的OLED_CF16x16数组中，需提前添加用到的汉字。
  *         每个汉字占16x16像素，横向排列。
  *         遍历字符串，每凑齐OLED_CHN_CHAR_WIDTH(=2)个字节视为一个汉字，
  *         在字模表中用strcmp查找匹配项，找到则显示对应点阵。
  *         未找到的汉字显示字模表末尾的默认图块（空字符串索引项）。
  * @warning 源文件必须保存为GB2312/GBK编码，否则汉字编码不匹配无法显示。
  */
void OLED_ShowChinese(uint8_t X, uint8_t Y, char *Chinese)
{
    uint8_t pChinese = 0;   /* 当前已收集的字节数（0~OLED_CHN_CHAR_WIDTH） */
    uint8_t pIndex;          /* 字模表索引 */
    char SingleChinese[OLED_CHN_CHAR_WIDTH + 1] = {0};  /* 单个汉字缓冲区+结束符 */

    for (uint8_t i = 0; Chinese[i] != '\0'; i++)
    {
        SingleChinese[pChinese] = Chinese[i];  /* 收集一个字节 */
        pChinese++;

        /* 凑齐一个汉字的字节数（GB2312为2字节） */
        if (pChinese >= OLED_CHN_CHAR_WIDTH)
        {
            pChinese = 0;  /* 重置计数器 */

            /* 在字模表中查找匹配的汉字
               遍历到空字符串索引项为止（哨兵值） */
            for (pIndex = 0; strcmp(OLED_CF16x16[pIndex].Index, "") != 0; pIndex++)
            {
                if (strcmp(OLED_CF16x16[pIndex].Index, SingleChinese) == 0)
                {
                    break;  /* 找到匹配，pIndex即为该汉字的字模索引 */
                }
            }
            /* 若未找到，pIndex停在空字符串哨兵位置，显示默认图块 */

            /* 计算第几个汉字：(i+1)/OLED_CHN_CHAR_WIDTH - 1
               每个汉字宽16像素，横向偏移 */
            OLED_ShowImage(X + ((i + 1) / OLED_CHN_CHAR_WIDTH - 1) * 16, Y,
                           16, 16, OLED_CF16x16[pIndex].Data);
        }
    }
}

/**
  * @brief  在指定位置显示一张图片（按页存储的点阵数据）
  * @param  X:      图片左上角X坐标，范围 0~127
  * @param  Y:      图片左上角Y坐标，范围 0~63
  * @param  Width:  图片宽度，范围 0~128
  * @param  Height: 图片高度，范围 0~64
  * @param  Image:  图片点阵数据指针（按页存储，每页Width字节）
  * @retval 无
  * @note   图片数据格式：按页(8像素高)存储，第j页第i列的数据为 Image[j*Width+i]。
  *         当Y不是8的整数倍时，图片会跨页显示：
  *         - 当前页：数据左移(Y%8)位，写入上半部分
  *         - 下一页：数据右移(8-Y%8)位，写入下半部分
  *         显示前先调用OLED_ClearArea清空目标区域，避免与已有内容混合。
  *         用 |= 操作写入，保留同字节内其他像素不被覆盖。
  */
void OLED_ShowImage(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height, const uint8_t *Image)
{
    /* 边界检查 */
    if (X > 127) return;
    if (Y > 63)  return;

    /* 先清空目标区域，防止新图片与旧内容叠加 */
    OLED_ClearArea(X, Y, Width, Height);

    /* 遍历图片涉及的每一页：(Height-1)/8+1 为向上取整的页数 */
    for (uint8_t j = 0; j < (Height - 1) / 8 + 1; j++)
    {
        /* 遍历每一列 */
        for (uint8_t i = 0; i < Width; i++)
        {
            if (X + i > 127) break;        /* 超出右边界 */
            if (Y / 8 + j > 7) return;     /* 超出下边界 */

            /* 写入当前页：图片数据左移(Y%8)位，对齐到当前页的起始行
               |= 保证不覆盖同字节内其他已写入的像素 */
            OLED_DisplayBuf[Y / 8 + j][X + i] |= Image[j * Width + i] << (Y % 8);

            /* 如果还有下一页，写入跨页的下半部分 */
            if (Y / 8 + j + 1 > 7) continue;  /* 已是最后一页，跳过 */

            /* 图片数据右移(8-Y%8)位，写入下一页的顶部 */
            OLED_DisplayBuf[Y / 8 + j + 1][X + i] |= Image[j * Width + i] >> (8 - Y % 8);
        }
    }
}

/**
  * @brief  使用 printf 风格格式化字符串并显示
  * @param  X:        字符串左上角X坐标
  * @param  Y:        字符串左上角Y坐标
  * @param  FontSize: 字体大小
  * @param  format:   格式化字符串（同printf语法）
  * @param  ...:      可变参数列表
  * @retval 无
  * @note   【修复】原代码用vsprintf无长度保护，格式化结果超过30字节会缓冲区溢出。
  *         改用vsnprintf并将缓冲区扩到64字节，保证安全。
  *         支持%d, %s, %c, %x, %f等标准格式符。
  */
void OLED_Printf(uint8_t X, uint8_t Y, uint8_t FontSize, char *format, ...)
{
    char String[64];   /* 格式化结果缓冲区，最大63字符+结束符 */
    va_list arg;

    va_start(arg, format);                    /* 初始化可变参数列表 */
    vsnprintf(String, sizeof(String), format, arg);  /* 安全格式化，自动截断 */
    va_end(arg);                              /* 结束可变参数处理 */

    OLED_ShowString(X, Y, String, FontSize);  /* 显示格式化后的字符串 */
}

/* ============================================================================
 * 第八部分：图形绘制函数
 * ============================================================================ */

/**
  * @brief  在指定位置画一个点（将对应像素置1）
  * @param  X: 点的X坐标，范围 0~127
  * @param  Y: 点的Y坐标，范围 0~63
  * @retval 无
  * @note   显存中 OLED_DisplayBuf[Y/8][X] 的第(Y%8)位对应该像素。
  *         用 |= (1<<bit) 将该位置1，不影响同字节其他位。
  */
void OLED_DrawPoint(uint8_t X, uint8_t Y)
{
    if (X > 127) return;
    if (Y > 63)  return;
    /* 将第(Y%8)位置1 */
    OLED_DisplayBuf[Y / 8][X] |= 0x01 << (Y % 8);
}

/**
  * @brief  读取指定位置像素的状态
  * @param  X: 点的X坐标，范围 0~127
  * @param  Y: 点的Y坐标，范围 0~63
  * @retval 1=像素点亮, 0=像素熄灭（坐标越界也返回0）
  * @note   读取 OLED_DisplayBuf[Y/8][X] 的第(Y%8)位。
  */
uint8_t OLED_GetPoint(uint8_t X, uint8_t Y)
{
    if (X > 127) return 0;
    if (Y > 63)  return 0;
    /* 测试第(Y%8)位，非零返回1，零返回0 */
    return (OLED_DisplayBuf[Y / 8][X] & (0x01 << (Y % 8))) ? 1 : 0;
}

/**
  * @brief  画一条直线（Bresenham 直线算法）
  * @param  X0: 起点X坐标
  * @param  Y0: 起点Y坐标
  * @param  X1: 终点X坐标
  * @param  Y1: 终点Y坐标
  * @retval 无
  * @note   Bresenham算法通过整数运算判断下一个像素走东还是东北，
  *         避免浮点运算，效率高。
  *         对水平线、垂直线直接特殊处理（简单循环）。
  *         对斜线通过坐标变换（交换端点、Y取反、XY交换）将所有方向的斜线
  *         统一到第一象限0~45度范围处理，画点时再根据标记还原坐标。
  *         变换标记：
  *         - yflag: Y方向取反过，还原时Y取负
  *         - xyflag: X和Y交换过，还原时交换X和Y
  */
void OLED_DrawLine(uint8_t X0, uint8_t Y0, uint8_t X1, uint8_t Y1)
{
    int16_t x, y, dx, dy, d, incrE, incrNE, temp;
    int16_t x0 = X0, y0 = Y0, x1 = X1, y1 = Y1;
    uint8_t yflag = 0, xyflag = 0;

    if (y0 == y1)  /* 水平线：Y相同，X从左到右画点 */
    {
        if (x0 > x1) { temp = x0; x0 = x1; x1 = temp; }  /* 保证x0<x1 */
        for (x = x0; x <= x1; x++) OLED_DrawPoint(x, y0);
    }
    else if (x0 == x1)  /* 垂直线：X相同，Y从上到下画点 */
    {
        if (y0 > y1) { temp = y0; y0 = y1; y1 = temp; }  /* 保证y0<y1 */
        for (y = y0; y <= y1; y++) OLED_DrawPoint(x0, y);
    }
    else  /* 斜线：用Bresenham算法 */
    {
        /* 变换1：保证x0 < x1（交换端点） */
        if (x0 > x1)
        {
            temp = x0; x0 = x1; x1 = temp;
            temp = y0; y0 = y1; y1 = temp;
        }

        /* 变换2：如果y0 > y1，将Y取反（保证y0<y1），记录yflag */
        if (y0 > y1)
        {
            y0 = -y0; y1 = -y1;
            yflag = 1;
        }

        /* 变换3：如果斜率>1（dy>dx），交换X和Y（保证斜率<=1），记录xyflag */
        if (y1 - y0 > x1 - x0)
        {
            temp = x0; x0 = y0; y0 = temp;
            temp = x1; x1 = y1; y1 = temp;
            xyflag = 1;
        }

        /* Bresenham核心参数（此时线段在第一象限0~45度范围内） */
        dx = x1 - x0;              /* X方向差 */
        dy = y1 - y0;              /* Y方向差 */
        incrE = 2 * dy;            /* 走东(E)时误差增量 */
        incrNE = 2 * (dy - dx);    /* 走东北(NE)时误差增量 */
        d = 2 * dy - dx;           /* 初始误差项 */
        x = x0; y = y0;

        /* 画起点，根据变换标记还原真实坐标 */
        if (yflag && xyflag)      OLED_DrawPoint(y, -x);   /* Y取反+XY交换 */
        else if (yflag)           OLED_DrawPoint(x, -y);   /* 仅Y取反 */
        else if (xyflag)          OLED_DrawPoint(y, x);    /* 仅XY交换 */
        else                      OLED_DrawPoint(x, y);    /* 无变换 */

        /* 逐点画线 */
        while (x < x1)
        {
            x++;
            if (d < 0) { d += incrE; }        /* 误差<0，下一点走东（X+1） */
            else       { y++; d += incrNE; }  /* 误差>=0，下一点走东北（X+1,Y+1） */

            /* 画当前点，还原坐标 */
            if (yflag && xyflag)      OLED_DrawPoint(y, -x);
            else if (yflag)           OLED_DrawPoint(x, -y);
            else if (xyflag)          OLED_DrawPoint(y, x);
            else                      OLED_DrawPoint(x, y);
        }
    }
}

/**
  * @brief  画一个矩形
  * @param  X:        矩形左上角X坐标
  * @param  Y:        矩形左上角Y坐标
  * @param  Width:    矩形宽度
  * @param  Height:   矩形高度
  * @param  IsFilled: 填充模式，OLED_UNFILLED(空心) 或 OLED_FILLED(实心)
  * @retval 无
  * @note   空心矩形：画上下两条水平线 + 左右两条垂直线。
  *         实心矩形：遍历矩形内所有像素逐个画点。
  */
void OLED_DrawRectangle(uint8_t X, uint8_t Y, uint8_t Width, uint8_t Height, uint8_t IsFilled)
{
    if (!IsFilled)  /* 空心矩形 */
    {
        /* 上下边：水平线 */
        for (uint8_t i = X; i < X + Width; i++)
        {
            OLED_DrawPoint(i, Y);               /* 上边 */
            OLED_DrawPoint(i, Y + Height - 1);  /* 下边 */
        }
        /* 左右边：垂直线 */
        for (uint8_t i = Y; i < Y + Height; i++)
        {
            OLED_DrawPoint(X, i);               /* 左边 */
            OLED_DrawPoint(X + Width - 1, i);   /* 右边 */
        }
    }
    else  /* 实心矩形：逐点填充 */
    {
        for (uint8_t i = X; i < X + Width; i++)
        {
            for (uint8_t j = Y; j < Y + Height; j++)
            {
                OLED_DrawPoint(i, j);
            }
        }
    }
}

/**
  * @brief  画一个三角形
  * @param  X0,Y0:    第一个顶点坐标
  * @param  X1,Y1:    第二个顶点坐标
  * @param  X2,Y2:    第三个顶点坐标
  * @param  IsFilled: 填充模式，OLED_UNFILLED(空心) 或 OLED_FILLED(实心)
  * @retval 无
  * @note   空心三角形：调用3次OLED_DrawLine画三条边。
  *         实心三角形：先求三个顶点的外接矩形（包围盒），
  *         再遍历包围盒内每个像素，用OLED_pnpoly射线法判断是否在三角形内，
  *         在内部则画点。算法简单但效率一般，小三角形够用。
  */
void OLED_DrawTriangle(uint8_t X0, uint8_t Y0, uint8_t X1, uint8_t Y1,
                       uint8_t X2, uint8_t Y2, uint8_t IsFilled)
{
    if (!IsFilled)  /* 空心三角形：画三条边 */
    {
        OLED_DrawLine(X0, Y0, X1, Y1);
        OLED_DrawLine(X0, Y0, X2, Y2);
        OLED_DrawLine(X1, Y1, X2, Y2);
    }
    else  /* 实心三角形 */
    {
        /* 计算包围盒的最小/最大坐标 */
        uint8_t minx = X0, miny = Y0, maxx = X0, maxy = Y0;
        int16_t vx[] = {X0, X1, X2};  /* 顶点X数组 */
        int16_t vy[] = {Y0, Y1, Y2};  /* 顶点Y数组 */

        if (X1 < minx) minx = X1;  if (X2 < minx) minx = X2;
        if (Y1 < miny) miny = Y1;  if (Y2 < miny) miny = Y2;
        if (X1 > maxx) maxx = X1;  if (X2 > maxx) maxx = X2;
        if (Y1 > maxy) maxy = Y1;  if (Y2 > maxy) maxy = Y2;

        /* 遍历包围盒内每个像素，判断是否在三角形内 */
        for (uint8_t i = minx; i <= maxx; i++)
        {
            for (uint8_t j = miny; j <= maxy; j++)
            {
                if (OLED_pnpoly(3, vx, vy, i, j)) OLED_DrawPoint(i, j);
            }
        }
    }
}

/**
  * @brief  画一个圆（Bresenham 圆算法）
  * @param  X:        圆心X坐标
  * @param  Y:        圆心Y坐标
  * @param  Radius:   半径
  * @param  IsFilled: 填充模式，OLED_UNFILLED(空心) 或 OLED_FILLED(实心)
  * @retval 无
  * @note   Bresenham圆算法利用圆的八对称性，只计算1/8圆弧的点，
  *         通过对称变换得到其余7个点，效率是逐点计算的8倍。
  *         误差项 d = 1 - R，根据d的正负决定下一点走东还是东南。
  *         填充圆：在每个x位置画一条从-y到+y的水平线（上下对称）。
  */
void OLED_DrawCircle(uint8_t X, uint8_t Y, uint8_t Radius, uint8_t IsFilled)
{
    int16_t x = 0, y = Radius, d = 1 - Radius, j;

    /* 画初始点（八对称）：(0,R)和(R,0)及其对称点 */
    OLED_DrawPoint(X + x, Y + y);   /* (x, y)   */
    OLED_DrawPoint(X - x, Y - y);   /* (-x, -y) */
    OLED_DrawPoint(X + y, Y + x);   /* (y, x)   */
    OLED_DrawPoint(X - y, Y - x);   /* (-y, -x) */

    if (IsFilled)
    {
        /* 初始填充：x=0时画一条从-y到+y的垂直线 */
        for (j = -y; j < y; j++) OLED_DrawPoint(X, Y + j);
    }

    /* 主循环：计算1/8圆弧（x从0到y） */
    while (x < y)
    {
        x++;
        if (d < 0) { d += 2 * x + 1; }              /* 走东：X+1 */
        else       { y--; d += 2 * (x - y) + 1; }   /* 走东南：X+1,Y-1 */

        /* 八对称画点：一个计算点生成8个圆周点 */
        OLED_DrawPoint(X + x, Y + y);   /* 第一象限上半 */
        OLED_DrawPoint(X + y, Y + x);   /* 第一象限下半 */
        OLED_DrawPoint(X - x, Y - y);   /* 第三象限下半 */
        OLED_DrawPoint(X - y, Y - x);   /* 第三象限上半 */
        OLED_DrawPoint(X + x, Y - y);   /* 第四象限上半 */
        OLED_DrawPoint(X + y, Y - x);   /* 第四象限下半 */
        OLED_DrawPoint(X - x, Y + y);   /* 第二象限下半 */
        OLED_DrawPoint(X - y, Y + x);   /* 第二象限上半 */

        if (IsFilled)
        {
            /* 填充：在x位置画上下两条水平线 */
            for (j = -y; j < y; j++)
            {
                OLED_DrawPoint(X + x, Y + j);   /* 右半 */
                OLED_DrawPoint(X - x, Y + j);   /* 左半 */
            }
            /* 在y位置画上下两条水平线（填补x和y之间的区域） */
            for (j = -x; j < x; j++)
            {
                OLED_DrawPoint(X - y, Y + j);   /* 左半 */
                OLED_DrawPoint(X + y, Y + j);   /* 右半 */
            }
        }
    }
}

/**
  * @brief  画一个椭圆（Bresenham 椭圆算法）
  * @param  X:        椭圆中心X坐标
  * @param  Y:        椭圆中心Y坐标
  * @param  A:        椭圆水平半轴长（X方向半径）
  * @param  B:        椭圆垂直半轴长（Y方向半径）
  * @param  IsFilled: 填充模式，OLED_UNFILLED(空心) 或 OLED_FILLED(实心)
  * @retval 无
  * @note   Bresenham椭圆算法将椭圆分为上下两部分处理：
  *         第一部分：斜率绝对值<1的区域（椭圆上下端），用d1判断走东还是东北
  *         第二部分：斜率绝对值>1的区域（椭圆左右端），用d2判断走东还是东北
  *         利用椭圆的四对称性，一个计算点生成4个椭圆点。
  *         【修复】原代码填充椭圆初始部分重复调用了两次OLED_DrawPoint(X, Y+j)，
  *         属于冗余代码，已删除重复调用。
  */
void OLED_DrawEllipse(uint8_t X, uint8_t Y, uint8_t A, uint8_t B, uint8_t IsFilled)
{
    int16_t x = 0, y = B, j;
    int16_t a = A, b = B;
    float d1, d2;

    /* 第一部分初始误差项 */
    d1 = (float)b * b + (float)a * a * (-b + 0.5f);

    if (IsFilled)
    {
        /* 初始填充：x=0时画一条从-y到+y的垂直线
           【修复】原代码此处重复画了两次同一个点，已删除冗余调用 */
        for (j = -y; j < y; j++)
        {
            OLED_DrawPoint(X, Y + j);
        }
    }

    /* 四对称画初始点(0, B) */
    OLED_DrawPoint(X + x, Y + y);   /* 第一象限 */
    OLED_DrawPoint(X - x, Y - y);   /* 第三象限 */
    OLED_DrawPoint(X - x, Y + y);   /* 第二象限 */
    OLED_DrawPoint(X + x, Y - y);   /* 第四象限 */

    /* ============== 第一部分：椭圆上半（斜率<1） ============== */
    while ((float)b * b * (x + 1) < (float)a * a * (y - 0.5f))
    {
        if (d1 <= 0)
        {
            d1 += (float)b * b * (2 * x + 3);   /* 走东：X+1 */
        }
        else
        {
            d1 += (float)b * b * (2 * x + 3) + (float)a * a * (-2 * y + 2);  /* 走东北 */
            y--;
        }
        x++;

        if (IsFilled)
        {
            /* 填充：在x位置画上下两条水平线 */
            for (j = -y; j < y; j++)
            {
                OLED_DrawPoint(X + x, Y + j);
                OLED_DrawPoint(X - x, Y + j);
            }
        }

        /* 四对称画点 */
        OLED_DrawPoint(X + x, Y + y);
        OLED_DrawPoint(X - x, Y - y);
        OLED_DrawPoint(X - x, Y + y);
        OLED_DrawPoint(X + x, Y - y);
    }

    /* ============== 第二部分：椭圆下半（斜率>1） ============== */
    /* 第二部分初始误差项，基于第一部分结束时的(x,y)计算 */
    d2 = (float)b * b * (x + 0.5f) * (x + 0.5f) +
         (float)a * a * (y - 1) * (y - 1) - (float)a * a * b * b;

    while (y > 0)
    {
        if (d2 <= 0)
        {
            d2 += (float)b * b * (2 * x + 2) + (float)a * a * (-2 * y + 3);  /* 走东 */
            x++;
        }
        else
        {
            d2 += (float)a * a * (-2 * y + 3);   /* 走北：Y-1 */
        }
        y--;

        if (IsFilled)
        {
            /* 填充：在x位置画上下两条水平线 */
            for (j = -y; j < y; j++)
            {
                OLED_DrawPoint(X + x, Y + j);
                OLED_DrawPoint(X - x, Y + j);
            }
        }

        /* 四对称画点 */
        OLED_DrawPoint(X + x, Y + y);
        OLED_DrawPoint(X - x, Y - y);
        OLED_DrawPoint(X - x, Y + y);
        OLED_DrawPoint(X + x, Y - y);
    }
}

/**
  * @brief  画一段圆弧或扇形（基于 Bresenham 圆算法 + 角度筛选）
  * @param  X:          圆心X坐标
  * @param  Y:          圆心Y坐标
  * @param  Radius:     半径
  * @param  StartAngle: 起始角度，范围 -180~180（水平向右为0，顺时针为正）
  * @param  EndAngle:   结束角度，范围 -180~180
  * @param  IsFilled:   填充模式，OLED_UNFILLED(仅圆弧) 或 OLED_FILLED(扇形填充)
  * @retval 无
  * @note   在Bresenham圆算法的基础上，每个圆周点先用OLED_IsInAngle判断
  *         是否在起止角度范围内，在范围内才画点，从而实现任意角度的圆弧。
  *         填充模式下，同时画从圆心到圆周的水平线（形成扇形）。
  *         角度定义：0度=正右方，顺时针递增，90度=正下方，180/-180=正左方，-90=正上方。
  */
void OLED_DrawArc(uint8_t X, uint8_t Y, uint8_t Radius,
                  int16_t StartAngle, int16_t EndAngle, uint8_t IsFilled)
{
    int16_t x = 0, y = Radius, d = 1 - Radius, j;

    /* 初始点：判断角度后画 */
    if (OLED_IsInAngle(x, y, StartAngle, EndAngle))   OLED_DrawPoint(X + x, Y + y);
    if (OLED_IsInAngle(-x, -y, StartAngle, EndAngle)) OLED_DrawPoint(X - x, Y - y);
    if (OLED_IsInAngle(y, x, StartAngle, EndAngle))   OLED_DrawPoint(X + y, Y + x);
    if (OLED_IsInAngle(-y, -x, StartAngle, EndAngle)) OLED_DrawPoint(X - y, Y - x);

    if (IsFilled)
    {
        /* 初始填充：x=0时，从圆心到圆周画点（判断角度） */
        for (j = -y; j < y; j++)
        {
            if (OLED_IsInAngle(0, j, StartAngle, EndAngle)) OLED_DrawPoint(X, Y + j);
        }
    }

    /* 主循环：Bresenham圆算法 */
    while (x < y)
    {
        x++;
        if (d < 0) { d += 2 * x + 1; }
        else       { y--; d += 2 * (x - y) + 1; }

        /* 八对称画点，每个点先判断是否在角度范围内 */
        if (OLED_IsInAngle(x, y, StartAngle, EndAngle))   OLED_DrawPoint(X + x, Y + y);
        if (OLED_IsInAngle(y, x, StartAngle, EndAngle))   OLED_DrawPoint(X + y, Y + x);
        if (OLED_IsInAngle(-x, -y, StartAngle, EndAngle)) OLED_DrawPoint(X - x, Y - y);
        if (OLED_IsInAngle(-y, -x, StartAngle, EndAngle)) OLED_DrawPoint(X - y, Y - x);
        if (OLED_IsInAngle(x, -y, StartAngle, EndAngle))  OLED_DrawPoint(X + x, Y - y);
        if (OLED_IsInAngle(y, -x, StartAngle, EndAngle))  OLED_DrawPoint(X + y, Y - x);
        if (OLED_IsInAngle(-x, y, StartAngle, EndAngle))  OLED_DrawPoint(X - x, Y + y);
        if (OLED_IsInAngle(-y, x, StartAngle, EndAngle))  OLED_DrawPoint(X - y, Y + x);

        if (IsFilled)
        {
            /* 填充：在x位置从圆心到圆周画点（上下两条） */
            for (j = -y; j < y; j++)
            {
                if (OLED_IsInAngle(x, j, StartAngle, EndAngle))  OLED_DrawPoint(X + x, Y + j);
                if (OLED_IsInAngle(-x, j, StartAngle, EndAngle)) OLED_DrawPoint(X - x, Y + j);
            }
            /* 填充：在y位置从圆心到圆周画点（上下两条） */
            for (j = -x; j < x; j++)
            {
                if (OLED_IsInAngle(-y, j, StartAngle, EndAngle)) OLED_DrawPoint(X - y, Y + j);
                if (OLED_IsInAngle(y, j, StartAngle, EndAngle))  OLED_DrawPoint(X + y, Y + j);
            }
        }
    }
}

/* ============================================================================
 * 第九部分：RTOS 自动刷新任务
 * ============================================================================ */

/**
  * @brief  OLED 自动刷新任务（RTOS Task）
  * @param  argument: 任务参数（未使用）
  * @retval 无
  * @note   独立任务周期性将显存缓冲区刷新到OLED硬件。
  *         业务任务只需调用OLED_Showxxx/OLED_Drawxxx写显存，无需关心刷新时机。
  *         刷新前获取互斥锁，保证刷新过程中显存不被其他任务修改，避免画面撕裂。
  *         刷新周期由 OLED_REFRESH_PERIOD_MS 宏控制，默认30ms（约33帧/秒）。
  *         软件I2C全屏刷新约需2~5ms，30ms周期CPU占用率约10%~15%。
  *
  *         任务创建示例（在MX_FREERTOS_Init或main中）：
  *         @code
  *         oledMutexHandle = osMutexNew(&oledMutex_attr);
  *         osThreadAttr_t attr = {.name="OledRefresh", .stack_size=512, .priority=osPriorityNormal};
  *         osThreadNew(StartOledRefreshTask, NULL, &attr);
  *         @endcode
  */
void StartOledRefreshTask(void *argument)
{
    for (;;)
    {
        OLED_LOCK();          /* 获取互斥锁，保护显存读取 */
        OLED_Update();        /* 全屏刷新 */
        OLED_UNLOCK();        /* 释放互斥锁 */
        osDelay(OLED_REFRESH_PERIOD_MS);  /* 延时，释放CPU */
    }
}
