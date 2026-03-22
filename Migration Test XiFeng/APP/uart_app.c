#include "uart_app.h"

extern uint8_t uart_rx_dma_buffer[BUFFER_SIZE]; // DMA ?????????

extern uint8_t ring_buffer_input[BUFFER_SIZE]; // ???????????????????????
extern struct rt_ringbuffer ring_buffer; // ??????????

extern uint8_t uart_data_buffer[BUFFER_SIZE]; // ?????????????

void Uart_Init(void)
{
  rt_ringbuffer_init(&ring_buffer, ring_buffer_input, BUFFER_SIZE);
  // ???huart2??????HWT101??huart1???
  HAL_UART_Receive_IT(&huart2, uart_rx_dma_buffer, 1); // ????§Ø????
}

void Uart_Task(void)
{
  uint16_t uart_data_len = rt_ringbuffer_data_len(&ring_buffer);
  if(uart_data_len > 0)
  {
    rt_ringbuffer_get(&ring_buffer, uart_data_buffer, uart_data_len);
    uart_data_buffer[uart_data_len] = '\0';
    /* ??????? */

    my_printf(&huart2, "Ringbuffer:%s\r\n", uart_data_buffer);
    
    memset(uart_data_buffer, 0, uart_data_len);
  }
}
