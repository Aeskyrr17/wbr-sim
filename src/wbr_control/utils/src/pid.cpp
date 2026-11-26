#include "pid.hpp"
#include "math.hpp"

PID::PID(float kp, float ki, float kd, float maxOut, float maxIOut, int mode)
    : mode(static_cast<uint8_t>(mode)), kp(kp), ki(ki), kd(kd), maxOut(maxOut), maxIOut(maxIOut)
{
}

void PID::Tuning(float tuning_kp, float tuning_ki, float tuning_kd)
{
    kp = tuning_kp;
    ki = tuning_ki;
    kd = tuning_kd;
}

void PID::UpdateResult(float vel)
{
    last_err_ = err_;
    err_ = ref - fdb;

    const float p_term = kp * err_;
    i_result_ = Numeric::LimitABS(i_result_ + ki * err_, maxIOut);
    const float d_term = (mode & PID_DVEL) ? (kd * vel) : (kd * (err_ - last_err_));

    result = Numeric::LimitABS(p_term + i_result_ + d_term, maxOut);
}

void PID::Clear()
{
    ref = fdb = 0.0f;
    err_ = last_err_ = 0.0f;
    i_result_ = result = 0.0f;
}
