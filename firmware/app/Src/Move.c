/**
 * @file    Move.c
 * @brief   电机动力分配：遥控指令 → 各电机推力计算
 */

#include "Move.h"
#include "math.h"
#include "RC.h"

/*
 * TIM8 runs at 2 MHz (0.5 us/count).
 * Limit the SG90 dial to 45-135 degrees:
 * For a 0.5-2.5 ms / 0-180 degree servo:
 * 45 deg = 1.0 ms = 2000 counts, 135 deg = 2.0 ms = 4000 counts.
 */
#define SG90S_45_DEG_CCR  2000U
#define SG90S_120_DEG_CCR 3667U
#define SG90S_135_DEG_CCR 4000U

static uint32_t SG90S_DialToCCR(uint8_t dial)
{
    return SG90S_45_DEG_CCR
        + ((uint32_t)dial * (SG90S_135_DEG_CCR - SG90S_45_DEG_CCR)) / 255U;
}

/* Main-servo pulse range: 0.5-2.5 ms, dial 0-225. */
#define MAIN_SERVO_MIN_CCR    1000U
#define MAIN_SERVO_CENTER_CCR 4000U
#define MAIN_SERVO_MAX_CCR    5000U
#define MAIN_SERVO_DIAL_MAX    225U

static uint32_t MainServo_DialToCCR(uint8_t dial)
{
    if (dial > MAIN_SERVO_DIAL_MAX)
        dial = MAIN_SERVO_DIAL_MAX;

    return MAIN_SERVO_MIN_CCR
        + ((uint32_t)dial * (MAIN_SERVO_MAX_CCR - MAIN_SERVO_MIN_CCR))
        / MAIN_SERVO_DIAL_MAX;
}

MotorPower RCPower;  // 全局电机推力结构体
float RCStep;        // 当前档位对应的灵敏度系数
int L_Servo;         // 舵机累积偏移量

// ============================================================
// 动力分配矩阵 [电机][控制指令]
// 控制指令索引：0=上下, 1=左右旋转(yaw), 2=前后, 3=左右平移
// ============================================================
// 快档(SC=2)：左右旋转0.2，左右平移0.3
static const float allocation_matrix_fast[10][4] = {
    // 电机1-4：水平电机（参与平面运动）
    {  0.0f,  0.20f,  1.0f, -0.30f},  // Motor 1: 左前
    {  0.0f, -0.20f,  1.0f,  0.30f},  // Motor 2: 右前
    {  0.0f, -0.20f, -1.0f, -0.30f},  // Motor 3: 左后
    {  0.0f,  0.20f, -1.0f,  0.30f},  // Motor 4: 右后
    // 电机5-8：垂直电机（只参与上下运动）
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 5: 左前
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 6: 右前
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 7: 左后
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 8: 右后
		// 电机9、10：附加电机（氮气加速）
	{ 0.0f,  0.0f,   1.0f,  0.0f},   // Motor 9: 左附加
    { 0.0f,  0.0f,   1.0f,  0.0f},   // Motor 10: 右附加
};

// 中档(SC=1)：左右旋转0.5，左右平移1.0
static const float allocation_matrix_mid[10][4] = {
    // 电机1-4：水平电机（参与平面运动）
    {  0.0f,  0.60f,  1.0f, -1.0f},  // Motor 1: 左前
    {  0.0f, -0.60f,  1.0f,  1.0f},  // Motor 2: 右前
    {  0.0f, -0.60f, -1.0f, -1.0f},  // Motor 3: 左后
    {  0.0f,  0.60f, -1.0f,  1.0f},  // Motor 4: 右后
    // 电机5-8：垂直电机（只参与上下运动）
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 5: 左前
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 6: 右前
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 7: 左后
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 8: 右后
		// 电机9、10：附加电机（氮气加速）
	{ 0.0f,  0.0f,   0.0f,  0.0f},   // Motor 9: 左附加
    { 0.0f,  0.0f,   0.0f,  0.0f},   // Motor 10: 右附加
};

// 慢档(SC=0)：左右旋转0.6，左右平移0.8
static const float allocation_matrix_slow[10][4] = {
    // 电机1-4：水平电机（参与平面运动）
    {  0.0f,  0.60f,  0.8f, -0.8f},  // Motor 1: 左前
    {  0.0f, -0.60f,  0.8f,  0.8f},  // Motor 2: 右前
    {  0.0f, -0.60f, -0.8f, -0.8f},  // Motor 3: 左后
    {  0.0f,  0.60f, -0.8f,  0.8f},  // Motor 4: 右后
    // 电机5-8：垂直电机（只参与上下运动）
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 5: 左前
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 6: 右前
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 7: 左后
    { -1.0f,  0.0f,   0.0f,  0.0f},   // Motor 8: 右后
		// 电机9、10：附加电机（氮气加速）
	{ 0.0f,  0.0f,   0.0f,  0.0f},   // Motor 9: 左附加
    { 0.0f,  0.0f,   0.0f,  0.0f},   // Motor 10: 右附加
};

/**
 * @brief  计算各电机推力（不含姿态 PID 修正）
 * @note   RC 通道映射：
 *           RC[1]/[2]: 左右平移     → command_left_right
 *           RC[3]/[4]: 前进/后退     → command_forward_back
 *           RC[5]/[6]: 上升/下降     → command_up_down
 *           RC[7]/[8]: 左右旋转(yaw) → command_yaw
 */
void RCPower_Calc(MotorPower *POWER, uint8_t *RC)
{
    // 速度档位：RC[SC] = -1(慢) / 0(中) / 1(快)
    if (RC[SC] == -1)      RCStep = 200.0f / 255.0f;  // 慢档: 最大200
    else if (RC[SC] == 0) RCStep = 300.0f / 255.0f;  // 中档: 最大300
    else                  RCStep = 450.0f / 255.0f;  // 快档: 最大450

    // 摇杆值 → 控制指令（正负方向相减得到±255）
    float command_up_down     = (float)(RC[5] - RC[6]);  // 上下
    // YAW PID开启时，摇杆改为调整目标角，不再直接叠加旋转推力
    float command_yaw          = (RC[YAW_PID_SWITCH] == 1U)
                               ? 0.0f : (float)(RC[1] - RC[2]);
    float command_forward_back = (float)(RC[3] - RC[4]); // 前后
    float command_left_right   = (float)(RC[8] - RC[7]);  // 左右平移（RC通道4）

    // 根据档位选择动力分配矩阵
    const float (*matrix)[4];
    if (RC[SC] == 1)
        matrix = allocation_matrix_fast;  // 快档
    else if (RC[SC] == 0)
        matrix = allocation_matrix_mid;   // 中档
    else
        matrix = allocation_matrix_slow;  // 慢档

    // 分配矩阵计算各电机推力
    POWER->MotorPow_1 = (matrix[0][0] * command_up_down
                       + matrix[0][1] * command_yaw
                       + matrix[0][2] * command_forward_back
                       + matrix[0][3] * command_left_right) * RCStep;
    POWER->MotorPow_2 = (matrix[1][0] * command_up_down
                       + matrix[1][1] * command_yaw
                       + matrix[1][2] * command_forward_back
                       - matrix[1][3] * command_left_right) * RCStep;
    POWER->MotorPow_3 = (matrix[2][0] * command_up_down
                       + matrix[2][1] * command_yaw
                       + matrix[2][2] * command_forward_back
                       + matrix[2][3] * command_left_right) * RCStep;
    POWER->MotorPow_4 = (matrix[3][0] * command_up_down
                       + matrix[3][1] * command_yaw
                       + matrix[3][2] * command_forward_back
                       - matrix[3][3] * command_left_right) * RCStep;
    POWER->MotorPow_5 = (matrix[4][0] * command_up_down
                       + matrix[4][1] * command_yaw
                       + matrix[4][2] * command_forward_back
                       + matrix[4][3] * command_left_right) * RCStep;
    POWER->MotorPow_6 = (matrix[5][0] * command_up_down
                       + matrix[5][1] * command_yaw
                       + matrix[5][2] * command_forward_back
                       + matrix[5][3] * command_left_right) * RCStep;
    POWER->MotorPow_7 = (matrix[6][0] * command_up_down
                       + matrix[6][1] * command_yaw
                       + matrix[6][2] * command_forward_back
                       + matrix[6][3] * command_left_right) * RCStep;
    POWER->MotorPow_8 = (matrix[7][0] * command_up_down
                       + matrix[7][1] * command_yaw
                       + matrix[7][2] * command_forward_back
                       + matrix[7][3] * command_left_right) * RCStep;
    POWER->MotorPow_9 = (matrix[8][0] * command_up_down
                       + matrix[8][1] * command_yaw
                       + matrix[8][2] * command_forward_back
                       + matrix[8][3] * command_left_right) * RCStep;
    POWER->MotorPow_10 = (matrix[9][0] * command_up_down
                       + matrix[9][1] * command_yaw
                       + matrix[9][2] * command_forward_back
                       + matrix[9][3] * command_left_right) * RCStep;
}

/**
 * @brief  舵机控制：SB选择主舵机或SG90，SA给出目标位置
 * @note   SB=0 → SG90：PC7/TIM8_CH2，拨轮范围映射为45~135度
 *         SB=1 → 主舵机：PC6/TIM8_CH1
 *         其他 → 主舵机回中，摄像头舵机转到120度
 */
void RCServo_Calc(uint8_t *RC)
{
    int Servo_CCR, Servo;

    // SB=1：SA控制主舵机 PC6/TIM8_CH1
    if (RC[SB] == 1)
    {
        Servo = RC[SA];  //不反转// 反转：滚轮增大时Servo变小
        Servo = Servo_Limit(Servo);
        Servo_CCR = (int)MainServo_DialToCCR((uint8_t)Servo);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, Servo_CCR);
    }
    // SB=0：SA控制SG90 PC7/TIM8_CH2
    else if (RC[SB] == 0)
    {
        /* The main servo is not written here, so it retains its last position. */
        uint32_t sg90s_ccr = SG90S_DialToCCR(RC[SA]);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, sg90s_ccr);
        // 保持当前输出，不做任何修改
    }
    // 其他档位：主舵机回中，摄像头舵机转到120度
    else
    {
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, MAIN_SERVO_CENTER_CCR);
        __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, SG90S_120_DEG_CCR);
    }
}

/**
 * @brief  舵机角度限幅 [0, 255]
 */
int Servo_Limit(int a)
{
    if (a >= 255) return 255;
    if (a <= 0)   return 0;
    return a;
}
