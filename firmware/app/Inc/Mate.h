/**
 * @file    Mate.h
 * @brief   主控制模块：函数声明
 */

#ifndef __MATE_H
#define __MATE_H

#include "PID.h"
#include "Move.h"

void Mate_Task(void);
void Mate_Init(void);
float constrain(float a);

#endif
