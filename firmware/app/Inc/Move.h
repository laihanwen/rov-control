/**
 * @file    Move.h
 * @brief   8推进器动力分配：极性映射、结构体与函数声明
 */

#ifndef __MOVE_H
#define __MOVE_H

#include "tim.h"
#include "PID.h"
#include "gpio.h"
#include "rov_config.h"

// 电机极性（统一来源于 rov_config.h，1=正转，-1=反转）
#define Motor_1Polarity  ROV_MOTOR_1_POLARITY   // 左前水平 (TIM3_CH1 / PA6)
#define Motor_2Polarity  ROV_MOTOR_2_POLARITY   // 右前水平 (TIM3_CH4 / PB1)
#define Motor_3Polarity  ROV_MOTOR_3_POLARITY   // 左后水平 (TIM3_CH3 / PB0)
#define Motor_4Polarity  ROV_MOTOR_4_POLARITY   // 右后水平 (TIM2_CH3 / PB10)
#define Motor_5Polarity  ROV_MOTOR_5_POLARITY   // 左前垂直 (TIM12_CH2 / PB15)
#define Motor_6Polarity  ROV_MOTOR_6_POLARITY   // 右前垂直 (TIM3_CH2 / PA7)
#define Motor_7Polarity  ROV_MOTOR_7_POLARITY   // 左后垂直 (TIM4_CH3 / PB8)
#define Motor_8Polarity  ROV_MOTOR_8_POLARITY   // 右后垂直 (TIM12_CH1 / PB14)

// 8推进器推力结构体
typedef struct {
    float MotorPow_1;   // 左前水平
    float MotorPow_2;   // 右前水平
    float MotorPow_3;   // 左后水平
    float MotorPow_4;   // 右后水平
    float MotorPow_5;   // 左前垂直
    float MotorPow_6;   // 右前垂直
    float MotorPow_7;   // 左后垂直
    float MotorPow_8;   // 右后垂直
} MotorPower;

// 函数声明
void RCPower_Calc(MotorPower *POWER, uint8_t *RC);
void RCServo_Calc(uint8_t *RC);
int  Servo_Limit(int a);

#endif
