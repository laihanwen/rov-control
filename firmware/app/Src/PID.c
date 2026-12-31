/**
 * @file    PID.c
 * @brief   位置式 PID 控制器实现（微分先行、平滑积分分离、条件抗饱和、真实 dt）
 */

#include <math.h>
#include <stddef.h>
#include "PID.h"
#include "rov_config.h"

// 全局 PID 实例（姿态控制）
PID_TYPE PID_pit, PID_yaw, PID_rol;

static float32_t PID_Wrap180(float32_t angle)
{
    while (angle > 180.0f)  angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

static void PID_UpdateCore(PID_TYPE *PID, float32_t error, float32_t measure,
                           float32_t dt_s, uint8_t wrap_meas,
                           uint8_t use_ext_rate, float32_t ext_rate_dps)
{
    float32_t dt_clamped = dt_s;
    if (dt_clamped < ROV_CONTROL_MIN_DT_S) dt_clamped = ROV_CONTROL_MIN_DT_S;
    if (dt_clamped > ROV_CONTROL_MAX_DT_S) dt_clamped = ROV_CONTROL_MAX_DT_S;
    float32_t dt_ratio = dt_clamped / ROV_CONTROL_NOMINAL_DT_S;

    PID->Error = error;

    // 有新鲜 H30 角速度时优先直接用陀螺仪做阻尼，否则回退为微分先行
    if (use_ext_rate)
    {
        PID->Differ = -ext_rate_dps * ROV_CONTROL_NOMINAL_DT_S;
        PID->PreMeasure = measure;
        PID->HasPrev = 1U;
    }
    else if (!PID->HasPrev)
    {
        PID->PreMeasure = measure;
        PID->HasPrev = 1U;
        PID->Differ = 0.0f;
    }
    else
    {
        float32_t d_meas = wrap_meas
                         ? PID_Wrap180(measure - PID->PreMeasure)
                         : (measure - PID->PreMeasure);
        PID->Differ = -d_meas / dt_ratio;
        PID->PreMeasure = measure;
    }

    PID->Pout = PID->P * error;
    PID->Dout = PID->D * PID->Differ;

    // 平滑积分分离 + 条件抗饱和：超阈值仅暂停累加，绝不瞬间清零 Iout
    float32_t preview = PID->Pout + PID->I * PID->Integral + PID->Dout;
    uint8_t in_band = (fabsf(error) <= PID->Ilimit) ? 1U : 0U;
    uint8_t sat_high = (preview >= PID->OutMax && error > 0.0f) ? 1U : 0U;
    uint8_t sat_low  = (preview <= PID->OutMin && error < 0.0f) ? 1U : 0U;
    PID->Ilimit_flag = in_band ? 1.0f : 0.0f;

    if (in_band && !sat_high && !sat_low)
    {
        PID->Integral += error * dt_ratio;
        if (PID->Integral > PID->Irang)  PID->Integral = PID->Irang;
        if (PID->Integral < -PID->Irang) PID->Integral = -PID->Irang;
    }

    PID->Iout   = PID->I * PID->Integral;
    PID->OutPut = PID->Pout + PID->Iout + PID->Dout;

    if (PID->OutPut < PID->OutMin) PID->OutPut = PID->OutMin;
    if (PID->OutPut > PID->OutMax) PID->OutPut = PID->OutMax;

    PID->PreError = error;
}

void PID_Init(PID_TYPE *PID, float32_t P, float32_t I, float32_t D,
              float32_t min, float32_t max)
{
    if (PID == NULL || max <= min) return;

    PID->P = P;
    PID->I = I;
    PID->D = D;
    PID->OutMin = min;
    PID->OutMax = max;
    PID->Ilimit = 10.0f;
    PID->Irang  = 100.0f;
    PID_Reset(PID);
}

void PID_Reset(PID_TYPE *PID)
{
    if (PID == NULL) return;
    PID->Error       = 0.0f;
    PID->PreError    = 0.0f;
    PID->PreMeasure  = 0.0f;
    PID->Differ      = 0.0f;
    PID->Integral    = 0.0f;
    PID->Ilimit_flag = 1.0f;
    PID->Pout        = 0.0f;
    PID->Iout        = 0.0f;
    PID->Dout        = 0.0f;
    PID->OutPut      = 0.0f;
    PID->HasPrev     = 0U;
}

void PID_Update(PID_TYPE *PID, float32_t target, float32_t measure, float32_t dt_s)
{
    if (PID == NULL) return;
    PID_UpdateCore(PID, target - measure, measure, dt_s, 0U, 0U, 0.0f);
}

void PID_UpdateWrapped(PID_TYPE *PID, float32_t target, float32_t measure, float32_t dt_s)
{
    if (PID == NULL) return;
    PID_UpdateCore(PID, PID_Wrap180(target - measure), measure, dt_s, 1U, 0U, 0.0f);
}

void PID_UpdateWithRate(PID_TYPE *PID, float32_t target, float32_t measure,
                        float32_t rate_dps, float32_t dt_s)
{
    if (PID == NULL) return;
    PID_UpdateCore(PID, target - measure, measure, dt_s, 0U, 1U, rate_dps);
}

void PID_UpdateWrappedWithRate(PID_TYPE *PID, float32_t target, float32_t measure,
                               float32_t rate_dps, float32_t dt_s)
{
    if (PID == NULL) return;
    PID_UpdateCore(PID, PID_Wrap180(target - measure), measure, dt_s, 1U, 1U, rate_dps);
}

void PID_Postion_Cal(PID_TYPE *PID, float32_t target, float32_t measure)
{
    PID_Update(PID, target, measure, ROV_CONTROL_NOMINAL_DT_S);
}
