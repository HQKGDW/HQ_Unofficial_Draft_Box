#include "motor_driver.h"

// 将速度值转换为PWM占空比的函数声明，static修饰表示仅本文件可见
static uint32_t Speed_To_PWM(int8_t speed); 
// 验证电机参数合法性的函数声明，static修饰表示仅本文件可见
static int8_t Motor_ValidateParams(Motor_t *motor); 

/**
 * @brief  创建并初始化电机控制结构体
 * @param  motor：指向Motor_t结构体的指针，用于存储电机硬件信息和运行状态 
 * @param  htim：PWM输出所用定时器的句柄
 * @param  channel：PWM输出通道（如TIM_CHANNEL_1等）
 * @param  in1_port：电机正转控制引脚的GPIO端口（如GPIOA）
 * @param  in1_pin：电机正转控制引脚的具体引脚（如GPIO_PIN_0）
 * @param  in2_port：电机反转控制引脚的GPIO端口 
 * @param  in2_pin：电机反转控制引脚的具体引脚 
 * @param  stby_port：电机待机控制引脚的GPIO端口（可选，传NULL表示不用）
 * @param  stby_pin：电机待机控制引脚的具体引脚（可选）
 * @param  reverse：电机转向是否反转标记（1为反转，0为正常）
 * @retval 0表示成功，-1表示参数错误等失败情况
 */
int8_t Motor_Create(Motor_t *motor,
                    TIM_HandleTypeDef *htim,
                    uint32_t channel,
                    GPIO_TypeDef *in1_port, uint16_t in1_pin,
                    GPIO_TypeDef *in2_port, uint16_t in2_pin,
                    GPIO_TypeDef *stby_port, uint16_t stby_pin,
                    uint8_t reverse)
{
    // 参数合法性检查，若motor、htim、in1_port、in2_port任意为NULL，返回-1
    if (!motor || !htim || !in1_port || !in2_port) return -1; 
    // 给电机结构体成员赋值，记录硬件相关配置
    motor->hw.htim = htim;             
    motor->hw.channel = channel;       
    motor->hw.in1_port = in1_port;     
    motor->hw.in1_pin = in1_pin;       
    motor->hw.in2_port = in2_port;     
    motor->hw.in2_pin = in2_pin;       
    motor->hw.stby_port = stby_port;   
    motor->hw.stby_pin = stby_pin;     
    motor->speed = 0;                   // 初始速度设为0
    motor->state = MOTOR_STATE_STOP;    // 初始状态设为停止
    motor->enable = 1;                  // 初始使能电机
    motor->reverse = reverse;           // 记录转向反转标记

    HAL_TIM_PWM_Start(htim, channel);   // 启动定时器的PWM输出功能
    // 若有stby引脚（非NULL），置高电平使能电机驱动（脱离待机）
    if (stby_port) HAL_GPIO_WritePin(stby_port, stby_pin, GPIO_PIN_SET); 
    // 初始将IN1、IN2置低，确保电机初始无驱动信号
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET); 
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET); 
    __HAL_TIM_SET_COMPARE(htim, channel, 0); // 初始PWM占空比设为0
    return 0; // 创建初始化成功，返回0
}

/**
 * @brief  设置电机转速
 * @param  motor：指向Motor_t结构体的指针，操作的电机对象
 * @param  speed：期望设置的速度值（范围一般 -100 ~ 100 等，需看实际约定）
 * @retval 0表示成功，-1表示参数错误或电机未使能等失败情况
 */
int8_t Motor_SetSpeed(Motor_t *motor, int8_t speed)
{
    // 先验证电机参数合法性，不合法返回-1
    if (Motor_ValidateParams(motor) != 0) return -1; 
    // 电机未使能时，无法设置速度，返回-1
    if (!motor->enable) return -1; 
    motor->speed = speed; // 记录期望速度到结构体

    // 根据reverse标记，确定实际作用到电机的速度方向
    int8_t actual_speed = motor->reverse ? -speed : speed; 
    // 将速度转换为PWM占空比数值
    uint32_t pwm_value = Speed_To_PWM(actual_speed); 

    if (actual_speed > 0) { // 实际速度大于0，控制电机正转
        // IN1置高、IN2置低，控制电机正转
        HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_SET); 
        HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_RESET); 
        motor->state = MOTOR_STATE_FORWARD; // 更新电机状态为正转
    } else if (actual_speed < 0) { // 实际速度小于0，控制电机反转
        // IN1置低、IN2置高，控制电机反转
        HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_RESET); 
        HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_SET); 
        motor->state = MOTOR_STATE_BACKWARD; // 更新电机状态为反转
    } else { // 实际速度为0，控制电机停止
        // IN1、IN2都置低，电机停止
        HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_RESET); 
        HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_RESET); 
        motor->state = MOTOR_STATE_STOP; // 更新电机状态为停止
    }
    // 设置定时器比较值，输出对应占空比PWM，控制电机转速
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, pwm_value); 
    return 0; // 设置成功，返回0
}

/**
 * @brief  停止电机运转
 * @param  motor：指向Motor_t结构体的指针，操作的电机对象
 * @retval 0表示成功，-1表示参数错误等失败情况
 */
int8_t Motor_Stop(Motor_t *motor)
{
    // 验证电机参数合法性，不合法返回-1
    if (Motor_ValidateParams(motor) != 0) return -1; 
    // IN1、IN2置低，切断电机驱动信号
    HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_RESET); 
    HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_RESET); 
    __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, 0); // PWM占空比设为0
    motor->speed = 0; // 记录速度为0
    motor->state = MOTOR_STATE_STOP; // 更新电机状态为停止
    return 0; // 停止操作成功，返回0
}

/**
 * @brief  获取电机当前状态
 * @param  motor：指向Motor_t结构体的指针，操作的电机对象
 * @retval 返回电机状态（MOTOR_STATE_STOP、MOTOR_STATE_FORWARD等，或MOTOR_STATE_ERROR）
 */
MotorState_t Motor_GetState(Motor_t *motor)
{
    // 验证电机参数合法性，不合法返回错误状态
    if (Motor_ValidateParams(motor) != 0) return MOTOR_STATE_ERROR; 
    return motor->state; // 返回电机当前状态
}

/**
 * @brief  使能或禁用电机
 * @param  motor：指向Motor_t结构体的指针，操作的电机对象
 * @param  enable：使能标记（1为使能，0为禁用）
 * @retval 0表示成功，-1表示参数错误等失败情况
 */
int8_t Motor_Enable(Motor_t *motor, uint8_t enable)
{
    // 验证电机参数合法性，不合法返回-1
    if (Motor_ValidateParams(motor) != 0) return -1; 
    motor->enable = enable; // 更新使能标记
    if (!enable) { // 若禁用电机
        // IN1、IN2置低，切断驱动信号
        HAL_GPIO_WritePin(motor->hw.in1_port, motor->hw.in1_pin, GPIO_PIN_RESET); 
        HAL_GPIO_WritePin(motor->hw.in2_port, motor->hw.in2_pin, GPIO_PIN_RESET); 
        __HAL_TIM_SET_COMPARE(motor->hw.htim, motor->hw.channel, 0); // PWM占空比设为0
        motor->speed = 0; // 速度置0
        motor->state = MOTOR_STATE_STOP; // 状态置为停止
    }
    return 0; // 操作成功，返回0
}

/**
 * @brief  将速度值转换为PWM占空比数值
 * @param  speed：输入的速度值（带符号，正负表示方向，绝对值表示速度大小）
 * @retval 返回计算得到的PWM占空比数值
 */
static uint32_t Speed_To_PWM(int8_t speed)
{
    // 取速度绝对值，用于计算占空比（方向已在别处处理）
    uint8_t abs_speed = (speed < 0) ? -speed : speed; 
    if (abs_speed == 0) return 0; // 速度为0，返回占空比0

    // 按比例计算占空比，MOTOR_PWM_PERIOD一般是PWM周期对应的计数值（如99对应100份）
    uint32_t pwm_value = (uint32_t)abs_speed * MOTOR_PWM_PERIOD / 100; 
    // 占空比过小（大于0且小于阈值）时，设为最小阈值，避免电机因占空比过低无法启动等
    if (pwm_value > 0 && pwm_value < MOTOR_MIN_PWM_THRESHOLD) pwm_value = MOTOR_MIN_PWM_THRESHOLD; 
    // 占空比超过周期最大值时，截断为最大值
    if (pwm_value > MOTOR_PWM_PERIOD) pwm_value = MOTOR_PWM_PERIOD; 
    return pwm_value; // 返回最终占空比数值
}

/**
 * @brief  验证电机参数是否合法
 * @param  motor：指向Motor_t结构体的指针，待验证的电机对象
 * @retval 0表示参数合法，-1表示参数不合法（如motor为NULL，或关键硬件指针为NULL）
 */
static int8_t Motor_ValidateParams(Motor_t *motor)
{
    // 若motor为NULL，或定时器句柄、IN1端口、IN2端口为NULL，返回-1表示参数非法
    if (!motor || !motor->hw.htim || !motor->hw.in1_port || !motor->hw.in2_port) return -1; 
    return 0; // 参数合法，返回0
}