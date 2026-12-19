#ifndef __DISPLAY_H
#define __DISPLAY_H

/* OLED 初始化（PB6=SCL, PB7=SDA 软件 IIC）并清屏 */
void Display_Init(void);

/* 刷新一次界面：三行数值 + 跟随进度条 + LED1 运行灯 + LED2 报警灯 */
void Display_Refresh(void);

#endif /* __DISPLAY_H */
