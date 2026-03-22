#include "uart_driver.h"


uint8_t uart_rx_dma_buffer[BUFFER_SIZE]; // DMA 读取缓冲区

uint8_t ring_buffer_input[BUFFER_SIZE]; // 环形缓冲区对应的线性数组
struct rt_ringbuffer ring_buffer; // 环形缓冲区

uint8_t uart_data_buffer[BUFFER_SIZE]; // 数据处理缓冲区

int Uart_Printf(UART_HandleTypeDef *huart, const char *format, ...)
{
	char buffer[512]; // 临时存储格式化后的字符串
	va_list arg;      // 处理可变参数
	int len;          // 最终字符串长度

	va_start(arg, format);
	// 安全地格式化字符串到 buffer
	len = vsnprintf(buffer, sizeof(buffer), format, arg);
	va_end(arg);

	// 通过 HAL 库发送 buffer 中的内容
	HAL_UART_Transmit(huart, (uint8_t *)buffer, (uint16_t)len, 0xFF);
	return len;
}

// 注意：HAL_UARTEx_RxEventCallback 已移至 usart.c 中实现，避免重复定义
// 如需处理USART1的DMA接收，请在usart.c的HAL_UARTEx_RxEventCallback中添加相应逻辑
