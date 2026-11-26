#include "odometry.hpp"
#include <cmath>

namespace chassis
{
void Odometry::Reset()
{
    for (int i = 0; i < 3; ++i)
    {
        state_[i] = 0;
        for (int j = 0; j < 3; ++j)
        {
            covariance_[i][j] = (i == j ? 10.0f : 0.0f);
        }
    }
    x = v = az = 0;
}

void Odometry::Update(const float q[4], const float acc[3], float wheel, float yaw)
{
    const float w = q[0], a = q[1], b = q[2], c = q[3];
    const float ax = (1 - 2 * (b * b + c * c)) * acc[0] + 2 * (a * b - w * c) * acc[1] +
                     2 * (a * c + w * b) * acc[2];
    const float ay = 2 * (a * b + w * c) * acc[0] + (1 - 2 * (a * a + c * c)) * acc[1] +
                     2 * (b * c - w * a) * acc[2];
    az = 2 * (a * c - w * b) * acc[0] + 2 * (b * c + w * a) * acc[1] +
         (1 - 2 * (a * a + b * b)) * acc[2];
    const float measurement[2] = {wheel, ax * std::cos(yaw) + ay * std::sin(yaw)};
    const float dt = timestep_, dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
    constexpr float qq = 5.0f;
    const float f[3][3] = {{1, dt, dt2 / 2}, {0, 1, dt}, {0, 0, 1}};
    // Preserve the original Q matrix, including its first diagonal term.
    const float noise[3][3] = {{dt3 / 20 * qq, dt4 / 8 * qq, dt3 / 6 * qq},
        {dt4 / 8 * qq, dt3 / 3 * qq, dt2 / 2 * qq}, {dt3 / 6 * qq, dt2 / 2 * qq, dt * qq}};
    float predicted[3]{}, fp[3][3]{}, p[3][3]{};
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            predicted[i] += f[i][j] * state_[j];
            for (int k = 0; k < 3; k++)
            {
                fp[i][j] += f[i][k] * covariance_[k][j];
            }
        }
    }
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            p[i][j] = noise[i][j];
            for (int k = 0; k < 3; k++)
            {
                p[i][j] += fp[i][k] * f[j][k];
            }
        }
    }
    const float s00 = p[1][1] + 0.1f, s01 = p[1][2], s10 = p[2][1], s11 = p[2][2] + 50.0f;
    const float determinant = s00 * s11 - s01 * s10;
    const float inv[2][2] = {{s11 / determinant, -s01 / determinant},
        {-s10 / determinant, s00 / determinant}};
    const float innovation[2] = {measurement[0] - predicted[1], measurement[1] - predicted[2]};
    float gain[3][2]{};
    for (int i = 0; i < 3; i++)
    {
        gain[i][0] = p[i][1] * inv[0][0] + p[i][2] * inv[1][0];
        gain[i][1] = p[i][1] * inv[0][1] + p[i][2] * inv[1][1];
        state_[i] = predicted[i] + gain[i][0] * innovation[0] + gain[i][1] * innovation[1];
        for (int j = 0; j < 3; j++)
        {
            covariance_[i][j] = p[i][j] - gain[i][0] * p[1][j] - gain[i][1] * p[2][j];
        }
    }
    x = state_[0];
    v = state_[1];
}
} // namespace chassis
