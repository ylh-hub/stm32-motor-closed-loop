#ifndef __CONTROL_H
#define __CONTROL_H

/* 创建电机控制任务（校准 + 闭环 PID + 旋钮/远程调目标 + 红外检测 + 保存触发） */
void TaskPrint_Create(void);

#endif /* __CONTROL_H */
