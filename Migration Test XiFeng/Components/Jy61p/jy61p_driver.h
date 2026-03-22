/**
 ******************************************************************************
 * @file    jy61p_driver.h
 * @brief   jy61p 陀螺仪驱动库头文件
 * @author  XiFeng
 * @date    2025-06-27
 ******************************************************************************
 * @attention
 * 
 * 本库专为HWT101陀螺仪传感器设计
 * 支持角速度、角度数据读取，寄存器配置，校准等功能
 * 提供低耦合接口，用户只需提供串口收发接口
 * 
 ******************************************************************************
 */

#ifndef __HWT101_DRIVER_H__
#define __HWT101_DRIVER_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include <stdarg.h>

// 用户需要实现的串口发送函数
extern int my_printf(UART_HandleTypeDef *huart, const char *format, ...);

// JY61P状态枚举
typedef enum {
    JY61P_STATE_IDLE = 0,        // 空闲
    JY61P_STATE_RECEIVING,       // 接收中
    JY61P_STATE_DATA_READY,      // 数据就绪
    JY61P_STATE_ERROR            // 错误
} JY61P_State_t;

// JY61P硬件配置结构体
typedef struct {
    UART_HandleTypeDef* huart;    // 串口句柄
    uint32_t timeout_ms;          // 超时时间
} JY61P_HW_t;

// JY61P数据结构体
typedef struct {
    float gyro_x;                 // 角速度X (°/s)
    float gyro_y;                 // 角速度Y (°/s)
    float gyro_z;                 // 角速度Z (°/s)
    float acc_x;                  // 加速度X (g)
    float acc_y;                  // 加速度Y (g)
    float acc_z;                  // 加速度Z (g)
    float roll;                   // 横滚角 (°)
    float pitch;                  // 俯仰角 (°)
    float yaw;                    // 偏航角 (°)
    uint16_t version;
    uint32_t timestamp;
    uint8_t data_valid;
} JY61P_Data_t;

// JY61P驱动实体结构体
typedef struct {
    JY61P_HW_t hw;               // 硬件配置
    JY61P_Data_t data;           // 传感器数据
    JY61P_State_t state;         // 当前状态
    uint8_t enable;              // 使能标志
    uint8_t rx_buffer[32];       // 接收缓冲区
    uint8_t rx_index;            // 接收索引
} JY61P_t;

// 协议常量
#define JY61P_PACKET_SIZE          11      // 数据包大小
#define JY61P_TIMEOUT_MS           1000    // 默认超时时间
#define JY61P_BUFFER_SIZE          128     // 接收缓冲区大小
#define JY61P_HEADER               0x55    // 数据包头
#define JY61P_TYPE_GYRO            0x52    // 角速度数据类型
#define JY61P_TYPE_ANGLE           0x53    // 角度数据类型
#define JY61P_TYPE_ACC             0x51
#define JY61P_CMD_HEADER1          0xFF    // 命令头1
#define JY61P_CMD_HEADER2          0xAA    // 命令头2
#define JY61P_UNLOCK_CODE1         0x69    // 解锁码1
#define JY61P_UNLOCK_CODE2         0x88    // 解锁码2
#define JY61P_UNLOCK_CODE3         0xB5    // 解锁码3
#define JY61P_REG_SAVE             0x00    // 保存寄存器
#define JY61P_REG_RRATE            0x03    // 输出速率寄存器

// JY61P函数声明
int8_t JY61P_Create(JY61P_t* jy61p, UART_HandleTypeDef* huart, uint32_t timeout_ms);
int8_t JY61P_ProcessBuffer(JY61P_t* jy61p, uint8_t* buffer, uint16_t length);
float JY61P_GetGyroZ(JY61P_t* jy61p);
float JY61P_GetYaw(JY61P_t* jy61p);
JY61P_Data_t* JY61P_GetData(JY61P_t* jy61p);
int8_t JY61P_SetBaudRate(JY61P_t* jy61p, uint8_t baud_code);
int8_t JY61P_SetOutputRate(JY61P_t* jy61p, uint8_t rate_code);
int8_t JY61P_StartManualCalibration(JY61P_t* jy61p);
int8_t JY61P_StopManualCalibration(JY61P_t* jy61p);
int8_t JY61P_ResetYaw(JY61P_t* jy61p);
int8_t JY61P_SaveConfig(JY61P_t* jy61p);
JY61P_State_t JY61P_GetState(JY61P_t* jy61p);
int8_t JY61P_Enable(JY61P_t* jy61p, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __HWT101_DRIVER_H__ */
// 协议兼容：本驱动所有实现与HWT101协议完全一致，可直接用于JY61P系列传感器。
// 所有接口、数据结构、宏定义均已重命名为JY61P前缀，便于后续维护和移植。
// 如需切换回HWT101，仅需替换头文件和实现文件即可。


