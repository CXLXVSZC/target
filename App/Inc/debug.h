#ifndef __DEBUG_H
#define __DEBUG_H

// 主循环调用，定时发送 VOFA+ JustFloat 数据
// USART1_TX DMA 和 USART1 中断由 CubeMX 配置
void Debug_Task(void);

#endif
