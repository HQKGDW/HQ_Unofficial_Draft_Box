#include "motor_app.h"

Motor_t left_motor;
Motor_t right_motor;

void Motor_Init(void)
{
    // 左电机：PWMA=TIM1_CH4(PE14), AIN1=PB12, AIN2=PB13
    Motor_Create(&left_motor, &htim1, TIM_CHANNEL_4, GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13, NULL, 0, 0);

    // 右电机：PWMB=TIM1_CH2(PE11), BIN1=PB14, BIN2=PB15
    Motor_Create(&right_motor, &htim1, TIM_CHANNEL_2, GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_15, NULL, 0, 0);
}