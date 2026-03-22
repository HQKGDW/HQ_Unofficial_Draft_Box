#ifndef BSP_SYSTEM_H
#define BSP_SYSTEM_H 

/* HAL库头文件 */
#include "main.h"
#include "tim.h"
#include "dma.h"
#include "gpio.h"
#include "i2c.h"
#include "usart.h"

/* C语言头文件 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

/* 组件库头文件 */
#include "hardware_iic.h"
#include "ringbuffer.h"
#include "pid.h"

/*驱动库头文件 */
#include "motor_driver.h"
#include "encoder_driver.h"
#include "jy61p_driver.h"
#include "uart_driver.h"
#include "oled.h"
#include "font.h"

/* 应用层头文件 */
#include "motor_app.h"
#include "oled_app.h"
#include "uart_app.h"
#include "gray_app.h"
#include "encoder_app.h"
#include "jy61p_app.h"
#include "pid_app.h"

/* 核心调度器头文件 */
#include "scheduler.h"
#include "scheduler_task.h"

/* 全局用户变量 */
extern Motor_t right_motor;
extern Motor_t left_motor;

#endif
