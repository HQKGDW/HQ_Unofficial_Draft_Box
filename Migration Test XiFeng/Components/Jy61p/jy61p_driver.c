/**
 ******************************************************************************
 * @file    jy61p_driver.c
 * @brief   JY61P 陀螺仪驱动库源文件
 * @author  XiFeng
 * @date    2025-06-27
 ******************************************************************************
 * @attention
 *
 * 本库专为JY61P陀螺仪传感器设计
 * 支持角速度、角度数据读取，寄存器配置，校准等功能
 * 提供低耦合接口，用户只需提供串口收发接口
 *
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
// JY61P驱动实现，协议兼容HWT101，所有功能、包格式、寄存器操作完全一致。
#include "jy61p_driver.h"
#include <string.h>

/* Private function prototypes -----------------------------------------------*/
static int8_t JY61P_ValidateParams(JY61P_t *jy61p);
static uint8_t JY61P_CalculateChecksum(uint8_t *data, uint8_t length);
static int8_t JY61P_ParseGyroPacket(JY61P_t *jy61p, uint8_t *packet);
static int8_t JY61P_ParseAnglePacket(JY61P_t *jy61p, uint8_t *packet);
static int8_t JY61P_ParseAccPacket(JY61P_t *jy61p, uint8_t *packet);
static float JY61P_ConvertGyroData(uint8_t low, uint8_t high);
static float JY61P_ConvertAngleData(uint8_t low, uint8_t high);
static float JY61P_ConvertAccData(uint8_t low, uint8_t high);
static int8_t JY61P_SendCommand(JY61P_t *jy61p, uint8_t reg_addr, uint16_t data);
static int8_t JY61P_UnlockRegister(JY61P_t *jy61p);

/**
 * @brief 创建JY61P实体
 */
int8_t JY61P_Create(JY61P_t* jy61p, UART_HandleTypeDef* huart, uint32_t timeout_ms)
{
    if (jy61p == NULL || huart == NULL)
    {
        return -1;
    }

    if (timeout_ms == 0)
    {
        timeout_ms = JY61P_TIMEOUT_MS;
    }

    jy61p->hw.huart = huart;
    jy61p->hw.timeout_ms = timeout_ms;

    memset(&jy61p->data, 0, sizeof(JY61P_Data_t));
    jy61p->state = JY61P_STATE_IDLE;
    jy61p->enable = 1;
    jy61p->rx_index = 0;
    memset(jy61p->rx_buffer, 0, sizeof(jy61p->rx_buffer));

    return 0;
}

/**
 * @brief 处理接收数据缓冲区
 */
int8_t JY61P_ProcessBuffer(JY61P_t* jy61p, uint8_t* buffer, uint16_t length)
{
    if (JY61P_ValidateParams(jy61p) != 0 || buffer == NULL || length == 0)
    {
        return -1;
    }

    if (!jy61p->enable)
    {
        return -1;
    }

    for (uint16_t i = 0; i < length; i++)
    {
        uint8_t byte = buffer[i];

        switch (jy61p->state)
        {
            case JY61P_STATE_IDLE:
                if (byte == JY61P_HEADER)
                {
                    jy61p->rx_buffer[0] = byte;
                    jy61p->rx_index = 1;
                    jy61p->state = JY61P_STATE_RECEIVING;
                }
                break;

            case JY61P_STATE_RECEIVING:
                jy61p->rx_buffer[jy61p->rx_index] = byte;
                jy61p->rx_index++;

                if (jy61p->rx_index >= JY61P_PACKET_SIZE)
                {
                    uint8_t calculated_checksum = JY61P_CalculateChecksum(jy61p->rx_buffer, JY61P_PACKET_SIZE - 1);
                    uint8_t received_checksum = jy61p->rx_buffer[JY61P_PACKET_SIZE - 1];

                    if (calculated_checksum == received_checksum)
                    {
                        uint8_t packet_type = jy61p->rx_buffer[1];

                        if (packet_type == JY61P_TYPE_ACC)
                        {
                            JY61P_ParseAccPacket(jy61p, jy61p->rx_buffer);
                        }
                        else if (packet_type == JY61P_TYPE_GYRO)
                        {
                            JY61P_ParseGyroPacket(jy61p, jy61p->rx_buffer);
                        }
                        else if (packet_type == JY61P_TYPE_ANGLE)
                        {
                            JY61P_ParseAnglePacket(jy61p, jy61p->rx_buffer);
                        }

                        jy61p->state = JY61P_STATE_DATA_READY;
                        jy61p->data.data_valid = 1;
                        jy61p->data.timestamp = HAL_GetTick();
                    }
                    else
                    {
                        jy61p->state = JY61P_STATE_ERROR;
                    }

                    jy61p->rx_index = 0;

                    if (jy61p->state == JY61P_STATE_ERROR)
                    {
                        jy61p->state = JY61P_STATE_IDLE;
                    }
                }
                break;

            case JY61P_STATE_DATA_READY:
                jy61p->state = JY61P_STATE_IDLE;
                i--;
                break;

            case JY61P_STATE_ERROR:
                jy61p->state = JY61P_STATE_IDLE;
                i--;
                break;

            default:
                jy61p->state = JY61P_STATE_IDLE;
                break;
        }
    }

    return 0;
}

/**
 * @brief 获取Z轴角速度
 */
float JY61P_GetGyroZ(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return 0.0f;
    }
    return jy61p->data.gyro_z;
}

/**
 * @brief 获取偏航角
 */
float JY61P_GetYaw(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return 0.0f;
    }
    return jy61p->data.yaw;
}

/**
 * @brief 获取数据指针
 */
JY61P_Data_t* JY61P_GetData(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return NULL;
    }
    return &jy61p->data;
}

/**
 * @brief 获取状态
 */
JY61P_State_t JY61P_GetState(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return JY61P_STATE_ERROR;
    }
    return jy61p->state;
}

/**
 * @brief 使能/禁用JY61P
 */
int8_t JY61P_Enable(JY61P_t* jy61p, uint8_t enable)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return -1;
    }
    jy61p->enable = enable;
    return 0;
}

/**
 * @brief 设置波特率
 */
int8_t JY61P_SetBaudRate(JY61P_t* jy61p, uint8_t baud_code)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return -1;
    }

    if (JY61P_UnlockRegister(jy61p) != 0)
    {
        return -1;
    }

    if (JY61P_SendCommand(jy61p, 0x04, baud_code) != 0)
    {
        return -1;
    }

    return JY61P_SaveConfig(jy61p);
}

/**
 * @brief 设置输出速率
 */
int8_t JY61P_SetOutputRate(JY61P_t* jy61p, uint8_t rate_code)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return -1;
    }

    if (JY61P_UnlockRegister(jy61p) != 0)
    {
        return -1;
    }

    if (JY61P_SendCommand(jy61p, JY61P_REG_RRATE, rate_code) != 0)
    {
        return -1;
    }

    return JY61P_SaveConfig(jy61p);
}

/**
 * @brief 开始手动校准
 */
int8_t JY61P_StartManualCalibration(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return -1;
    }

    if (JY61P_UnlockRegister(jy61p) != 0)
    {
        return -1;
    }

    return JY61P_SendCommand(jy61p, 0x01, 0x01);
}

/**
 * @brief 停止手动校准
 */
int8_t JY61P_StopManualCalibration(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return -1;
    }

    if (JY61P_UnlockRegister(jy61p) != 0)
    {
        return -1;
    }

    return JY61P_SendCommand(jy61p, 0x01, 0x00);
}

/**
 * @brief 重置偏航角
 */
int8_t JY61P_ResetYaw(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return -1;
    }

    if (JY61P_UnlockRegister(jy61p) != 0)
    {
        return -1;
    }

    return JY61P_SendCommand(jy61p, 0x01, 0x04);
}

/**
 * @brief 保存配置
 */
int8_t JY61P_SaveConfig(JY61P_t* jy61p)
{
    if (JY61P_ValidateParams(jy61p) != 0)
    {
        return -1;
    }

    return JY61P_SendCommand(jy61p, JY61P_REG_SAVE, 0x00);
}

/* Private functions ---------------------------------------------------------*/

/**
 * @brief 参数验证
 */
static int8_t JY61P_ValidateParams(JY61P_t *jy61p)
{
    if (jy61p == NULL || jy61p->hw.huart == NULL)
    {
        return -1;
    }
    return 0;
}

/**
 * @brief 计算校验和
 */
static uint8_t JY61P_CalculateChecksum(uint8_t *data, uint8_t length)
{
    uint8_t checksum = 0;
    for (uint8_t i = 0; i < length; i++)
    {
        checksum += data[i];
    }
    return checksum;
}

/**
 * @brief 解析加速度数据包
 */
static int8_t JY61P_ParseAccPacket(JY61P_t *jy61p, uint8_t *packet)
{
    jy61p->data.acc_x = JY61P_ConvertAccData(packet[2], packet[3]);
    jy61p->data.acc_y = JY61P_ConvertAccData(packet[4], packet[5]);
    jy61p->data.acc_z = JY61P_ConvertAccData(packet[6], packet[7]);
    return 0;
}

/**
 * @brief 解析角速度数据包
 */
static int8_t JY61P_ParseGyroPacket(JY61P_t *jy61p, uint8_t *packet)
{
    jy61p->data.gyro_x = JY61P_ConvertGyroData(packet[2], packet[3]);
    jy61p->data.gyro_y = JY61P_ConvertGyroData(packet[4], packet[5]);
    jy61p->data.gyro_z = JY61P_ConvertGyroData(packet[6], packet[7]);
    return 0;
}

/**
 * @brief 解析角度数据包
 */
static int8_t JY61P_ParseAnglePacket(JY61P_t *jy61p, uint8_t *packet)
{
    jy61p->data.roll = JY61P_ConvertAngleData(packet[2], packet[3]);
    jy61p->data.pitch = JY61P_ConvertAngleData(packet[4], packet[5]);
    jy61p->data.yaw = JY61P_ConvertAngleData(packet[6], packet[7]);
    return 0;
}

/**
 * @brief 转换加速度数据
 */
static float JY61P_ConvertAccData(uint8_t low, uint8_t high)
{
    int16_t raw_data = (int16_t)((high << 8) | low);
    return (float)raw_data / 32768.0f * 16.0f;
}

/**
 * @brief 转换角速度数据
 */
static float JY61P_ConvertGyroData(uint8_t low, uint8_t high)
{
    int16_t raw_data = (int16_t)((high << 8) | low);
    return (float)raw_data / 32768.0f * 2000.0f;
}

/**
 * @brief 转换角度数据
 */
static float JY61P_ConvertAngleData(uint8_t low, uint8_t high)
{
    int16_t raw_data = (int16_t)((high << 8) | low);
    return (float)raw_data / 32768.0f * 180.0f;
}

/**
 * @brief 发送命令
 */
static int8_t JY61P_SendCommand(JY61P_t *jy61p, uint8_t reg_addr, uint16_t data)
{
    uint8_t cmd[5];
    cmd[0] = JY61P_CMD_HEADER1;
    cmd[1] = JY61P_CMD_HEADER2;
    cmd[2] = reg_addr;
    cmd[3] = (uint8_t)(data & 0xFF);
    cmd[4] = (uint8_t)((data >> 8) & 0xFF);

    HAL_StatusTypeDef status = HAL_UART_Transmit(jy61p->hw.huart, cmd, 5, jy61p->hw.timeout_ms);
    return (status == HAL_OK) ? 0 : -1;
}

/**
 * @brief 解锁寄存器
 */
static int8_t JY61P_UnlockRegister(JY61P_t *jy61p)
{
    if (JY61P_SendCommand(jy61p, JY61P_UNLOCK_CODE1, 0x0000) != 0)
    {
        return -1;
    }
    HAL_Delay(10);

    if (JY61P_SendCommand(jy61p, JY61P_UNLOCK_CODE2, 0x0000) != 0)
    {
        return -1;
    }
    HAL_Delay(10);

    if (JY61P_SendCommand(jy61p, JY61P_UNLOCK_CODE3, 0x0000) != 0)
    {
        return -1;
    }
    HAL_Delay(10);

    return 0;
}

// 本文件所有实现与JY61P协议完全兼容，适用于JY61P系列传感器。
