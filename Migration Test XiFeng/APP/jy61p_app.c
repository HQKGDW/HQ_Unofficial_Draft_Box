#include "jy61p_app.h"
#include "oled_app.h"
#include "ringbuffer.h"
#include <string.h>

// JY61P全局实体
JY61P_t jy61p;

// 新增：累计偏航角变量
float oled_jy61p_yaw_acc = 0.0f;
static float last_yaw = 0.0f;
static float last_gyro_z = 0.0f;
static uint32_t data_update_time = 0;
static int yaw_round = 0; // 记录跨越次数

static uint8_t jy61p_ring_buffer_input[JY61P_BUFFER_SIZE];
static struct rt_ringbuffer jy61p_ring_buffer;
uint8_t jy61p_uart_rx_dma_buffer[JY61P_BUFFER_SIZE];

/**
 * @brief JY61P初始化
 */
void Jy61p_Init(void)
{
    // 创建JY61P实体
    JY61P_Create(&jy61p, &huart2, 1000);
    
    // 设置输出速率
    JY61P_SetOutputRate(&jy61p, 9);
    
    // 初始化环形缓冲区
    rt_ringbuffer_init(&jy61p_ring_buffer, jy61p_ring_buffer_input, JY61P_BUFFER_SIZE);
    
    // 启动DMA接收
    HAL_UARTEx_ReceiveToIdle_DMA(&huart2, jy61p_uart_rx_dma_buffer, JY61P_BUFFER_SIZE);
    __HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT);
    
    data_update_time = HAL_GetTick();
}

/**
 * @brief UART空闲中断回调
 */
void Jy61p_UART_IdleCallback(uint8_t *data, uint16_t len)
{
    rt_ringbuffer_put(&jy61p_ring_buffer, data, len);
}

/**
 * @brief JY61P数据处理任务
 */
void Jy61p_DataTask(void)
{
    // 处理环形缓冲区中的数据
    while (rt_ringbuffer_data_len(&jy61p_ring_buffer) >= JY61P_PACKET_SIZE)
    {
        uint8_t temp_buf[JY61P_PACKET_SIZE];
        rt_ringbuffer_get(&jy61p_ring_buffer, temp_buf, JY61P_PACKET_SIZE);
        JY61P_ProcessBuffer(&jy61p, temp_buf, JY61P_PACKET_SIZE);
    }
    
    // 更新oled_app.c的全局变量
    JY61P_Data_t* data = JY61P_GetData(&jy61p);
    if (data && data->data_valid)
    {
        oled_jy61p_acc_x = data->acc_x;
        oled_jy61p_acc_y = data->acc_y;
        oled_jy61p_acc_z = data->acc_z;
        oled_jy61p_gyro_x = data->gyro_x;
        oled_jy61p_gyro_y = data->gyro_y;
        oled_jy61p_gyro_z = data->gyro_z;
        oled_jy61p_roll = data->roll;
        oled_jy61p_pitch = data->pitch;
        oled_jy61p_yaw = (int)(data->yaw); // 取整
        
        // 新增：累计偏航角逻辑
        float delta = data->yaw - last_yaw;
        if (delta > 180.0f) {
            yaw_round--;
        } else if (delta < -180.0f) {
            yaw_round++;
        }
        oled_jy61p_yaw_acc = (int)(data->yaw + 360.0f * yaw_round); // 取整
        
        // 更新时间戳
        data_update_time = HAL_GetTick();
        
        // 保存历史数据
        last_yaw = data->yaw;
        last_gyro_z = data->gyro_z;
    }
}

/**
 * @brief JY61P OLED显示任务
 */
void Jy61p_OledTask(void)
{
    // 可以在这里添加特定的OLED显示逻辑
    // 目前数据已经在Jy61p_DataTask中更新到oled_app的全局变量
}

/**
 * @brief 获取JY61P实体指针
 */
JY61P_t* Jy61p_GetInstance(void)
{
    return &jy61p;
}

/**
 * @brief 检查数据是否有效
 */
uint8_t Jy61p_IsDataValid(void)
{
    JY61P_Data_t* data = JY61P_GetData(&jy61p);
    if (data == NULL)
    {
        return 0;
    }
    
    // 检查数据是否在合理时间内更新
    uint32_t current_time = HAL_GetTick();
    if (current_time - data_update_time > 1000) // 1秒超时
    {
        return 0;
    }
    
    return data->data_valid;
}

/**
 * @brief 重置JY61P偏航角
 */
int8_t Jy61p_ResetYaw(void)
{
    return JY61P_ResetYaw(&jy61p);
}

/**
 * @brief 开始JY61P校准
 */
int8_t Jy61p_StartCalibration(void)
{
    return JY61P_StartManualCalibration(&jy61p);
}

/**
 * @brief 停止JY61P校准
 */
int8_t Jy61p_StopCalibration(void)
{
    return JY61P_StopManualCalibration(&jy61p);
}
