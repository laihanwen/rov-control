/**
 * @file    PID.h
 * @brief   PID 控制器数据结构与函数声明
 */

#ifndef INC_PID_H_
#define INC_PID_H_

#include <stdint.h>
#include <stdbool.h>

typedef float float32_t;

/**
 * @brief  PID 控制器结构体
 */
typedef struct {
    float32_t P, I, D;           // 比例、积分、微分系数
    float32_t Error;             // 当前误差
    float32_t PreError;          // 上一次误差
    float32_t PreMeasure;        // 上一次测量值（用于微分先行）
    float32_t Differ;            // 微分项（测量值变化率，按标称周期归一化）
    float32_t Integral;          // 积分累积值（按标称周期归一化）
    float32_t Ilimit;            // 积分分离阈值
    float32_t Ilimit_flag;       // 当前是否在积分分离带内（1=允许累加，0=暂停累加）
    float32_t Irang;             // 积分限幅范围
    float32_t Pout, Iout, Dout;  // P/I/D 分量
    float32_t OutPut;            // PID 总输出
    float32_t OutMin, OutMax;    // 输出限幅
    uint8_t   HasPrev;           // 是否已有上一次测量值
} PID_TYPE;

void PID_Init(PID_TYPE *PID, float32_t P, float32_t I, float32_t D,
              float32_t min, float32_t max);
void PID_Reset(PID_TYPE *PID);
void PID_Update(PID_TYPE *PID, float32_t target, float32_t measure, float32_t dt_s);
void PID_UpdateWrapped(PID_TYPE *PID, float32_t target, float32_t measure, float32_t dt_s);
void PID_UpdateWithRate(PID_TYPE *PID, float32_t target, float32_t measure,
                        float32_t rate_dps, float32_t dt_s);
void PID_UpdateWrappedWithRate(PID_TYPE *PID, float32_t target, float32_t measure,
                               float32_t rate_dps, float32_t dt_s);
void PID_Postion_Cal(PID_TYPE *PID, float32_t target, float32_t measure);

#endif
