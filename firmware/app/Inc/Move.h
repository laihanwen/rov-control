/**
 * @file    Move.h
 * @brief   电机动力分配：宏定义、结构体、函数声明
 */

#ifndef __MOVE_H
#define __MOVE_H

#include "tim.h"
#include "PID.h"
#include "gpio.h"

// 电机极性（补偿机械安装方向与分配矩阵定义的差异，1=正转，-1=反转）
#define Motor_1Polarity   1   // 左前水平电机
#define Motor_2Polarity  -1   // 右后水平电机
#define Motor_3Polarity  -1   // 左后水平电机
#define Motor_4Polarity   1   // 右前水平电机
#define Motor_5Polarity   1   // 左前垂直电机
#define Motor_6Polarity  -1   // 右前垂直电机
#define Motor_7Polarity  -1   // 左后垂直电机
#define Motor_8Polarity  -1   // 右后垂直电机
#define Motor_9Polarity   1   // 左附加
#define Motor_10Polarity  1   // 右附加

// 电机推力结构体
typedef struct {
    float MotorPow_1;   // 左前水平
    float MotorPow_2;   // 右后水平
    float MotorPow_3;   // 左后水平
    float MotorPow_4;   // 右前水平
    float MotorPow_5;   // 左前垂直
    float MotorPow_6;   // 右前垂直
    float MotorPow_7;   // 左后垂直
    float MotorPow_8;   // 右后垂直
	float MotorPow_9;   // 左附加
    float MotorPow_10;  // 右附加
} MotorPower;

// 函数声明
void RCPower_Calc(MotorPower *POWER, uint8_t *RC);
void RCServo_Calc(uint8_t *RC);
int  Servo_Limit(int a);

#endif
