#ifndef __MOTOR_DRIVER_H__
#define __MOTOR_DRIVER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

typedef enum {
    MOTOR_STATE_STOP = 0,
    MOTOR_STATE_FORWARD,
    MOTOR_STATE_BACKWARD,
    MOTOR_STATE_ERROR
} MotorState_t;

typedef struct {
    TIM_HandleTypeDef* htim;        // PWM定时器
    uint32_t channel;               // PWM通道
    GPIO_TypeDef* in1_port;         // IN1端口
    uint16_t in1_pin;               // IN1引脚
    GPIO_TypeDef* in2_port;         // IN2端口
    uint16_t in2_pin;               // IN2引脚
    GPIO_TypeDef* stby_port;        // STBY端口（可选）
    uint16_t stby_pin;              // STBY引脚（可选）
} MotorHW_t;

typedef struct {
    MotorHW_t hw;
    int8_t speed;
    MotorState_t state;
    uint8_t enable;
    uint8_t reverse;
} Motor_t;

#define MOTOR_SPEED_MAX         100
#define MOTOR_SPEED_MIN         -100
#define MOTOR_PWM_PERIOD        99
#define MOTOR_MIN_PWM_THRESHOLD 10

int8_t Motor_Create(Motor_t* motor,
                    TIM_HandleTypeDef* htim,
                    uint32_t channel,
                    GPIO_TypeDef* in1_port, uint16_t in1_pin,
                    GPIO_TypeDef* in2_port, uint16_t in2_pin,
                    GPIO_TypeDef* stby_port, uint16_t stby_pin,
                    uint8_t reverse);

int8_t Motor_SetSpeed(Motor_t* motor, int8_t speed);
int8_t Motor_Stop(Motor_t* motor);
MotorState_t Motor_GetState(Motor_t* motor);
int8_t Motor_Enable(Motor_t* motor, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_DRIVER_H__ */
