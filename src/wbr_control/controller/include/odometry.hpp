#pragma once

namespace chassis
{
// Portable 3-state version of User/Task/Inc/odometry.hpp and KalmanFilter.
class Odometry
{
public:
    explicit Odometry(float timestep = 0.001f) : timestep_(timestep)
    {
        Reset();
    }

    void Update(const float quaternion[4], const float accel[3], float wheel_velocity, float yaw);
    void Reset();
    float x = 0, v = 0, az = 0;

private:
    float state_[3]{};
    float covariance_[3][3]{};
    float timestep_;
};
} // namespace chassis
