/**
 * @file    Mate.c
 * @brief   8推进器主控制循环：遥控 → 推力分配 → PID修正 → 分组抗饱和 → PWM输出
 */

#include "Mate.h"
#include "PID.h"
#include "Move.h"
#include "imu.h"
#include "usart.h"
#include "RC.h"
#include "tim.h"
#include "iwdg.h"
#include "rov_config.h"
#include "telemetry.h"
#include <math.h>
#include <string.h>

// PID 修正系数（0=关闭, 1=全开）
float yaw_xishu  = 0;
float pit_xishu  = 2;
float roll_xishu = 1;
float rc_xishu   = 1;

// PWM 中位值及限幅
float midvalue = ROV_PWM_NEUTRAL_US;

// YAW PID 相关
float yaw_target = 0;
float yaw_micro_rate_dps = 8.0f;          // YAW微操满杆速度，单位：度/秒
static uint8_t last_yaw_pid_state = 0;    // 上一帧YAW PID开关状态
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
 * @brief 按推进器分组计算姿态优先抗饱和缩放系数（水平与垂直互不干扰）
 */
static float Compute_Group_RC_Scale(const float *pid_dev, const float *rc_dev,
                                    int start, int count)
{
    float scale = 1.0f;
    for (int i = start; i < start + count; ++i)
    {
        float pid_abs = fabsf(pid_dev[i]);
        float rc_abs = fabsf(rc_dev[i]);
        if (pid_abs >= ROV_PWM_MAX_DEV_US)
        {
            return 0.0f;
        }
        if ((pid_dev[i] >= 0.0f && rc_dev[i] > 0.0f) ||
            (pid_dev[i] <= 0.0f && rc_dev[i] < 0.0f))
        {
            if (pid_abs + rc_abs > ROV_PWM_MAX_DEV_US)
            {
                float s = (ROV_PWM_MAX_DEV_US - pid_abs) / rc_abs;
                if (s < scale)
                    scale = s;
            }
        }
    }
    return scale;
}

/**
 * @brief  PWM 占空比限幅 [midvalue - ROV_PWM_MAX_DEV_US, midvalue + ROV_PWM_MAX_DEV_US]
 */
float constrain(float a)
{
    if (a >= midvalue + ROV_PWM_MAX_DEV_US) return midvalue + ROV_PWM_MAX_DEV_US;
    if (a <= midvalue - ROV_PWM_MAX_DEV_US) return midvalue - ROV_PWM_MAX_DEV_US;
    return a;
}

/**
 * @brief  系统初始化：PID参数、IMU配置、定时器PWM启动、最后启动看门狗
 */
void Mate_Init(void)
{
    PID_Init(&PID_yaw, 3.0f, 0.0f, 0.02f, -100, 100);
    PID_Init(&PID_pit, 5.5f, 0.0f, 0.01f, -400, 400);
    PID_Init(&PID_rol, 5.0f, 0.0f, 0.0f,  -200, 200);
    h30_configure();

    RC_ResetLinkState();
    Telemetry_Reset();

    // 启动 8 推进器 PWM（映射与 Mate_Task 完全一致）
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_1);  // Motor 1: 左前水平 (PA6)
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_4);  // Motor 2: 右前水平 (PB1)
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_3);  // Motor 3: 左后水平 (PB0)
    HAL_TIM_PWM_Start(&htim2,  TIM_CHANNEL_3);  // Motor 4: 右后水平 (PB10)
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2);  // Motor 5: 左前垂直 (PB15)
    HAL_TIM_PWM_Start(&htim3,  TIM_CHANNEL_2);  // Motor 6: 右前垂直 (PA7)
    HAL_TIM_PWM_Start(&htim4,  TIM_CHANNEL_3);  // Motor 7: 左后垂直 (PB8)
    HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_1);  // Motor 8: 右后垂直 (PB14)

    // 启动舵机 PWM：主舵机 PC6/TIM8_CH1，SG90 PC7/TIM8_CH2
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);

    // 初始化 8 推进器中位
    uint32_t neutral = (uint32_t)ROV_PWM_NEUTRAL_US;
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_1, neutral);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_4, neutral);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_3, neutral);
    __HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_3, neutral);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, neutral);
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_2, neutral);
    __HAL_TIM_SET_COMPARE(&htim4,  TIM_CHANNEL_3, neutral);
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, neutral);

    // 主舵机初始位置：PC6/TIM8_CH1，2.0 ms
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 4000U);
    // SG90 上电转到 90 度：TIM8 计数频率 2 MHz，3000 计数 = 1.5 ms
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, 3000U);
    // 遥控数据到来前保持 SA 在中位，防止首轮任务把 SG90 拉回 0 度
    MyRCKey[SA] = 127;

    pit_target = 0.0f;
    pit_target_cmd = 0.0f;
    pit_increase_active = 0;
    pit_last_tick = HAL_GetTick();

    // 所有阻塞初始化完成后再开启独立看门狗，避免上电余量不足
    MX_IWDG_Init();
}

/**
 * @brief  主控制任务（每10ms执行一次）
 */
void Mate_Task(void)
{
    uint8_t rc_keys[MyRcLength];
    FLOAT_Angle angle_snap;
    uint32_t now_ms;
    uint8_t rc_alive;

    HAL_IWDG_Refresh(&hiwdg);

    if (imu_data_ready) imu_data_ready = 0;
    HAL_Delay(10);

    now_ms = HAL_GetTick();
    RC_GetSnapshot(rc_keys);
    rc_alive = RC_IsLinkAlive(now_ms);

    // ===== 1. 遥控器指令计算（断连保护：归零推进器推力并平滑退出特殊姿态） =====
    if (!rc_alive)
    {
        for (uint8_t i = 1U; i <= 8U; ++i)
            rc_keys[i] = 0U;
        rc_keys[SD] = 0U;
        rc_keys[SI] = 0U;
        rc_keys[YAW_PID_SWITCH] = 0U;
        memset(&RCPower, 0, sizeof(RCPower));
    }
    else
    {
        RCPower_Calc(&RCPower, rc_keys);
        RCServo_Calc(rc_keys);
    }

    // 原子读取 IMU 姿态，避免与 USART1 中断产生撕裂读
    IMU_GetSnapshot(&angle_snap, NULL, NULL, NULL);

    // ===== 2. RcData[9]独立控制YAW PID，上升沿锁定当前航向 =====
    if (rc_keys[YAW_PID_SWITCH] == 1U && last_yaw_pid_state == 0U)
    {
        yaw_target = Yaw_Wrap180(angle_snap.yaw);
        PID_yaw.PreError = 0.0f;
        PID_yaw.Integral = 0.0f;
    }

    // PID开启后，原左右自旋摇杆用于缓慢增减YAW目标角
    if (rc_keys[YAW_PID_SWITCH] == 1U)
    {
        float yaw_stick = ((float)rc_keys[2] - (float)rc_keys[1]) / 255.0f;
        yaw_target += yaw_stick * yaw_micro_rate_dps * TASK_DT_S;
        yaw_target = Yaw_Wrap180(yaw_target);
    }
    yaw_xishu = (rc_keys[YAW_PID_SWITCH] == 1U) ? 1.0f : 0.0f;
    last_yaw_pid_state = rc_keys[YAW_PID_SWITCH];

    // ===== 2.1 SD使能PITCH；SI按住增加到最多45度，松开保持 =====
    Pitch_Target_Update(now_ms, rc_keys[SD], rc_keys[SI]);

    // ===== 3. PID 计算 =====
    float yaw_error = Yaw_Wrap180(yaw_target - angle_snap.yaw);
    PID_Postion_Cal(&PID_yaw, yaw_error,  0.0f);
    PID_Postion_Cal(&PID_rol, 0.0f,       angle_snap.rol);
    PID_Postion_Cal(&PID_pit, pit_target, angle_snap.pit);

    // ===== 4. 姿态修正力 + 遥控推力 合并 =====
    float pid_dev[ROV_THRUSTER_COUNT];
    float rc_dev[ROV_THRUSTER_COUNT];

    // 4a. 电机1-4：水平电机（yaw），电机5-8：垂直电机（roll/pitch）
    pid_dev[0] = -yaw_xishu * PID_yaw.OutPut;
    pid_dev[1] =  yaw_xishu * PID_yaw.OutPut;
    pid_dev[2] =  yaw_xishu * PID_yaw.OutPut;
    pid_dev[3] = -yaw_xishu * PID_yaw.OutPut;
    pid_dev[4] = -roll_xishu * PID_rol.OutPut + pit_xishu * PID_pit.OutPut;
    pid_dev[5] =  roll_xishu * PID_rol.OutPut + pit_xishu * PID_pit.OutPut;
    pid_dev[6] = -roll_xishu * PID_rol.OutPut - pit_xishu * PID_pit.OutPut;
    pid_dev[7] =  roll_xishu * PID_rol.OutPut - pit_xishu * PID_pit.OutPut;

    // 4b. 遥控器推力
    const float *rc_arr = (const float *)&RCPower;
    for (uint8_t i = 0U; i < ROV_THRUSTER_COUNT; ++i)
        rc_dev[i] = rc_xishu * rc_arr[i];

    // 4c. 水平/垂直分组独立抗饱和（俯仰/横滚饱和不会清零水平推力）
    float horiz_scale = Compute_Group_RC_Scale(pid_dev, rc_dev, 0, 4);
    float vert_scale  = Compute_Group_RC_Scale(pid_dev, rc_dev, 4, 4);

    // 4d. 合并并输出 PWM
    float t1 = constrain(midvalue + Motor_1Polarity * (pid_dev[0] + rc_dev[0] * horiz_scale));
    float t2 = constrain(midvalue + Motor_2Polarity * (pid_dev[1] + rc_dev[1] * horiz_scale));
    float t3 = constrain(midvalue + Motor_3Polarity * (pid_dev[2] + rc_dev[2] * horiz_scale));
    float t4 = constrain(midvalue + Motor_4Polarity * (pid_dev[3] + rc_dev[3] * horiz_scale));
    float t5 = constrain(midvalue + Motor_5Polarity * (pid_dev[4] + rc_dev[4] * vert_scale));
    float t6 = constrain(midvalue + Motor_6Polarity * (pid_dev[5] + rc_dev[5] * vert_scale));
    float t7 = constrain(midvalue + Motor_7Polarity * (pid_dev[6] + rc_dev[6] * vert_scale));
    float t8 = constrain(midvalue + Motor_8Polarity * (pid_dev[7] + rc_dev[7] * vert_scale));

    // ===== 5. PWM 输出到 TIM =====
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_1, (uint32_t)(t1 + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_4, (uint32_t)(t2 + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_3, (uint32_t)(t3 + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim2,  TIM_CHANNEL_3, (uint32_t)(t4 + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, (uint32_t)(t5 + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim3,  TIM_CHANNEL_2, (uint32_t)(t6 + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim4,  TIM_CHANNEL_3, (uint32_t)(t7 + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_1, (uint32_t)(t8 + 0.5f));

    // USART2 上行 24 字节欧拉角遥测（最高 10 Hz，非阻塞中断发送）
    Telemetry_Task();

    HAL_IWDG_Refresh(&hiwdg);
}
