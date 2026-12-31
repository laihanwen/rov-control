/**
 * @file    Mate.c
 * @brief   主控制循环：遥控 → 电机推力计算 → PID修正 → PWM输出
 */
/*
                   _ooOoo_
                  o8888888o
                  88" . "88
                  (| -_- |)
                  O\  =  /O
               ____/`---'\____
             .'  \\|     |//  `.
            /  \\|||  :  |||//  \
           /  _||||| -:- |||||-  \
           |   | \\\  -  /// |   |
           | \_|  ''\---/''  |   |
           \  .-\__  `-`  ___/-. /
         ___`. .'  /--.--\  `. . __
      ."" '<  `.___\_<|>_/___.'  >'"".
     | | :  `- \`.;`\ _ /`;.`/ - ` : | |
     \  \ `-.   \_ __\ /__ _/   .-` /  /
======`-.____`-.___\_____/___.-`____.-'======
                   `=---='
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
            佛祖保佑       永无BUG
*/

#include "Mate.h"
#include "PID.h"
#include "Move.h"
#include "imu.h"
#include "usart.h"
#include "RC.h"
#include "tim.h"
#include "iwdg.h"
#include <math.h>

// PID 修正系数（0=关闭, 1=全开）
float yaw_xishu  = 0;
float pit_xishu  = 2;
float roll_xishu = 1;
float rc_xishu   = 1;

// PWM 中位值及限幅
float midvalue = 1488;

// YAW PID 相关
float yaw_target = 0;
float yaw_micro_rate_dps = 8.0f;          // YAW微操满杆速度，单位：度/秒
static uint8_t last_yaw_pid_state = 0;   // 上一帧YAW PID开关状态
// YAW微操使用的标称任务周期 10ms
static const float TASK_DT_S = 0.01f;

// PITCH：SD使能，SI按住累加；松开保持，SD关闭后平滑回零
static const float PIT_MAX_DEG = 45.0f;
static const float PIT_INCREASE_DPS = 5.0f;  // SI按住时每秒增加的角度
static const float PIT_SLEW_DPS = 45.0f;     // 实际PID目标的最大变化速度
static float pit_target = 0.0f;
static float pit_target_cmd = 0.0f;
static uint32_t pit_last_tick = 0;
static uint8_t pit_increase_active = 0;

/**
 * @brief 按实际经过时间更新PITCH目标，计时支持HAL毫秒计数回绕。
 */
static void Pitch_Target_Update(uint32_t now_ms, uint8_t sd, uint8_t si)
{
    float dt_s = (uint32_t)(now_ms - pit_last_tick) * 0.001f;
    float max_step = PIT_SLEW_DPS * dt_s;
    float err;
    pit_last_tick = now_ms;

    if (sd != 1U)
    {
        // 关闭SD立即清除累计命令，送入PID的目标仍按限速回到0度。
        pit_target_cmd = 0.0f;
    }
    else if (pit_increase_active)
    {
        // 结算上一轮至本轮的按住时间，包含检测到松开时的最后一段。
        pit_target_cmd += PIT_INCREASE_DPS * dt_s;
        if (pit_target_cmd > PIT_MAX_DEG)
            pit_target_cmd = PIT_MAX_DEG;
    }
    // 首次按下只开始计时，避免把按下前的间隔计入；松开后停止累加。
    pit_increase_active = (sd == 1U && si == 1U) ? 1U : 0U;

    err = pit_target_cmd - pit_target;
    if (err > max_step)
        pit_target += max_step;
    else if (err < -max_step)
        pit_target -= max_step;
    else
        pit_target = pit_target_cmd;
}

// 外部引用
extern PID_TYPE PID_pit, PID_yaw, PID_rol;
extern MotorPower RCPower;
extern IWDG_HandleTypeDef hiwdg;

/**
 * @brief 将YAW角度或误差归一化到[-180, 180]度
 */
static float Yaw_Wrap180(float angle)
{
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

/**
 * @brief  PWM 占空比限幅 [midvalue-450, midvalue+450]
 */
float constrain(float a)
{
    if (a >= midvalue + 450) return midvalue + 450;
    if (a <= midvalue - 450) return midvalue - 450;
    return a;
}

/**
 * @brief  系统初始化：PID参数、IMU配置、看门狗、定时器PWM启动
 */
void Mate_Init(void)
{
    PID_Init(&PID_yaw, 3.0f, 0.0f, 0.02f, -100, 100);
    PID_Init(&PID_pit, 5.5f, 0.0f, 0.01f, -400, 400);
    PID_Init(&PID_rol, 5.0f, 0.0f, 0.0f,  -200, 200);
    h30_configure();

    MX_IWDG_Init();

    // 启动电机 PWM
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_1);  // Motor 1
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_2);  // Motor 2
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_3);  // Motor 3
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_4);  // Motor 4
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);  // Motor 5
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);  // Motor 6
    HAL_TIM_PWM_Start(&htim4,  TIM_CHANNEL_3);  // Motor 7
    HAL_TIM_PWM_Start(&htim2,  TIM_CHANNEL_3);  // Motor 8
	HAL_TIM_PWM_Start(&htim2,  TIM_CHANNEL_2);  // Motor 9
	HAL_TIM_PWM_Start(&htim2,  TIM_CHANNEL_1);  // Motor 10
    // 启动舵机 PWM：主舵机 PC6/TIM8_CH1，SG90 PC7/TIM8_CH2
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);

    // 初始化电机中位
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_1, 1488);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_2, 1488);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_3, 1488);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_4, 1488);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, 1488);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 1488);
    __HAL_TIM_SET_COMPARE(&htim4,  TIM_CHANNEL_3, 1488);
    __HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_3, 1488);
    // 主舵机初始位置：PC6/TIM8_CH1，2.0 ms
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 4000);
    // SG90 上电转到 90 度：TIM8 计数频率 2 MHz，3000 计数 = 1.5 ms
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 3000);
    // 遥控数据到来前保持 SA 在中位，防止首轮任务把 SG90 拉回 0 度
    MyRCKey[SA] = 127;
	__HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_1, 1488);
	__HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_2, 1488);
    pit_target = 0.0f;
    pit_target_cmd = 0.0f;
    pit_increase_active = 0;
    pit_last_tick = HAL_GetTick();
}

/**
 * @brief  主控制任务（每10ms执行一次）
 */
void Mate_Task(void)
{
    uint8_t rc_keys[MyRcLength];
    HAL_IWDG_Refresh(&hiwdg);

    if (imu_data_ready) imu_data_ready = 0;
    HAL_Delay(10);
    RC_GetSnapshot(rc_keys);

    // ===== 1. 遥控器指令计算 =====
    RCPower_Calc(&RCPower, rc_keys);
    RCServo_Calc(rc_keys);

    // ===== 2. RcData[9]独立控制YAW PID，上升沿锁定当前航向 =====
    if (rc_keys[YAW_PID_SWITCH] == 1U && last_yaw_pid_state == 0U)
    {
        yaw_target = Yaw_Wrap180(Angle_Measure.yaw);
        PID_yaw.PreError = 0.0f;
        PID_yaw.Integral = 0.0f;
    }

    // PID开启后，原左右自旋摇杆用于缓慢增减YAW目标角
    if (rc_keys[YAW_PID_SWITCH] == 1U)
    {
        // 符号方向与PID关闭时的直接自旋方向保持一致
        float yaw_stick = ((float)rc_keys[2] - (float)rc_keys[1]) / 255.0f;
        yaw_target += yaw_stick * yaw_micro_rate_dps * TASK_DT_S;
        yaw_target = Yaw_Wrap180(yaw_target);
    }
    yaw_xishu = (rc_keys[YAW_PID_SWITCH] == 1U) ? 1.0f : 0.0f;
    last_yaw_pid_state = rc_keys[YAW_PID_SWITCH];

    // ===== 2.1 SD使能PITCH；SI按住增加到最多45度，松开保持 =====
    Pitch_Target_Update(HAL_GetTick(), rc_keys[SD], rc_keys[SI]);

    // ===== 3. PID 计算 =====
    // YAW使用最短角度误差，避免跨越+/-180度时产生大幅突变
    float yaw_error = Yaw_Wrap180(yaw_target - Angle_Measure.yaw);
    PID_Postion_Cal(&PID_yaw, yaw_error, 0.0f);
    PID_Postion_Cal(&PID_rol, 0,          Angle_Measure.rol);
    PID_Postion_Cal(&PID_pit, pit_target, Angle_Measure.pit);

    // ===== 4. 姿态修正力 + 遥控推力 合并 =====
    float pid_dev[10], rc_dev[10];

    // 4a. PID 姿态修正力
    // 电机1-4：水平电机（yaw），电机5-8：垂直电机（roll/pitch）
    pid_dev[0] = -yaw_xishu * PID_yaw.OutPut;
    pid_dev[1] =  yaw_xishu * PID_yaw.OutPut;
    pid_dev[2] =  yaw_xishu * PID_yaw.OutPut;
    pid_dev[3] = -yaw_xishu * PID_yaw.OutPut;
    pid_dev[4] = -roll_xishu * PID_rol.OutPut + pit_xishu * PID_pit.OutPut;
    pid_dev[5] =  roll_xishu * PID_rol.OutPut + pit_xishu * PID_pit.OutPut;
    pid_dev[6] = -roll_xishu * PID_rol.OutPut - pit_xishu * PID_pit.OutPut;
    pid_dev[7] =  roll_xishu * PID_rol.OutPut - pit_xishu * PID_pit.OutPut;
	pid_dev[8] = 0;//-yaw_xishu * PID_yaw.OutPut;
    pid_dev[9] = 0;// yaw_xishu * PID_yaw.OutPut;

    // 4b. 遥控器推力
    for (int i = 0; i < 10; i++)
        rc_dev[i] = rc_xishu * ((float *)&RCPower)[i];

    // 4c. 防饱和缩放（姿态优先：PID 力不足时自动削减遥控推力）
    float rc_scale = 1.0f;
    for (int i = 0; i < 10; i++) {
        float pid_abs = fabs(pid_dev[i]);
        if (pid_abs >= 450.0f) {
            rc_scale = 0.0f;  // PID 满载，强制关闭遥控推力
        } else {
            if ((pid_dev[i] >= 0 && rc_dev[i] > 0) || (pid_dev[i] <= 0 && rc_dev[i] < 0)) {
                if (pid_abs + fabs(rc_dev[i]) > 450.0f) {
                    float s = (450.0f - pid_abs) / fabs(rc_dev[i]);
                    if (s < rc_scale) rc_scale = s;
                }
            }
        }
    }

    // 4d. 合并并输出 PWM
    float t1 = constrain(midvalue + Motor_1Polarity * (pid_dev[0] + rc_dev[0] * rc_scale));
    float t2 = constrain(midvalue + Motor_2Polarity * (pid_dev[1] + rc_dev[1] * rc_scale));
    float t3 = constrain(midvalue + Motor_3Polarity * (pid_dev[2] + rc_dev[2] * rc_scale));
    float t4 = constrain(midvalue + Motor_4Polarity * (pid_dev[3] + rc_dev[3] * rc_scale));
    float t5 = constrain(midvalue + Motor_5Polarity * (pid_dev[4] + rc_dev[4] * rc_scale));
    float t6 = constrain(midvalue + Motor_6Polarity * (pid_dev[5] + rc_dev[5] * rc_scale));
    float t7 = constrain(midvalue + Motor_7Polarity * (pid_dev[6] + rc_dev[6] * rc_scale));
    float t8 = constrain(midvalue + Motor_8Polarity * (pid_dev[7] + rc_dev[7] * rc_scale));
	float t9 = constrain(midvalue + Motor_9Polarity * (rc_dev[8] * rc_scale));
    float t10 = constrain(midvalue + Motor_10Polarity * (rc_dev[9] * rc_scale));

    // ===== 5. PWM 输出到 TIM =====
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_1, t1);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_4, t2);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_3, t3);
    __HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_3, t4);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, t5);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_2, t6);
    __HAL_TIM_SET_COMPARE(&htim4,  TIM_CHANNEL_3, t7);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, t8);
	__HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_1, t9);
    __HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_2, t10);

    HAL_IWDG_Refresh(&hiwdg);
}
