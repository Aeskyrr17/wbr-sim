#pragma once

#include <cstdint>

enum PidModeType
{
    PID_POSITION = 0x01,
    PID_DVEL = 0x02,
};

class PID
{
public:
    uint8_t mode;
    float kp, ki, kd;
    float ref = 0.0f;
    float fdb = 0.0f;
    float result = 0.0f;
    float maxOut;
    float maxIOut;

    PID(float kp, float ki, float kd, float maxOut, float maxIOut, int mode = PID_POSITION);
    void Tuning(float tuning_kp, float tuning_ki, float tuning_kd);
    void UpdateResult(float vel = 0.0f);
    void Clear();

private:
    float err_ = 0.0f;
    float last_err_ = 0.0f;
    float i_result_ = 0.0f;
};
