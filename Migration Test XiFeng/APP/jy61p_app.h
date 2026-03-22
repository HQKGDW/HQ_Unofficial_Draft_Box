#ifndef __JY61P_APP_H__
#define __JY61P_APP_H__

#include "bsp_system.h"

// 函数声明
void Jy61p_Init(void);
void Jy61p_DataTask(void);
void Jy61p_OledTask(void);
void Jy61p_UART_IdleCallback(uint8_t *data, uint16_t len);

// 辅助函数
JY61P_t* Jy61p_GetInstance(void);
uint8_t Jy61p_IsDataValid(void);
int8_t Jy61p_ResetYaw(void);
int8_t Jy61p_StartCalibration(void);
int8_t Jy61p_StopCalibration(void);

// 全局变量声明
extern JY61P_t jy61p;
extern uint8_t jy61p_uart_rx_dma_buffer[];

#endif
