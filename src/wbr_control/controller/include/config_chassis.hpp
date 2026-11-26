#pragma once
#include <cstdint>

enum jump_stage_e
{
    DONT,
    EXTENDING,
    INAIR
};

enum chassis_state_e
{
    RELAX = 0,
    RECOVER,
    FLATTEN,
    NEUTRAL,
    NORMAL,
    OFFGROUND,
    SPIN,
    GOSTAIR,
    JUMP
};

namespace chassis
{
// Fixed tendon force used for controller spring compensation.
constexpr float SpringCompensationForce = 430.0f;

constexpr float Lfly = 0.25f;
constexpr float Lswitch = 0.25f;
constexpr float spin_len_amp = 0.08f;
constexpr float spin_len_omega = 2.94395f;
constexpr float spin_rate_default = 8.0f;
constexpr float spin_rate_limit = 10.0f;
constexpr float spin_rate_acceleration = 20.0f;
constexpr float alpha_eq_coeff[3] = {0.280918f, -1.101757f, 1.232768f};

// Defaults match the standalone firmware reference; the simulator overwrites
// all physical values from the compiled MJCF scene.
struct LegParameters
{
    float link1 = 0.220f, link2 = 0.260f;
    float wheel_radius = 0.06f, wheel_mass = 0.21f;
    float spring_p1_radius = 0.03f;
    float spring_p1_angle = 0.2164f - 1.5707963267948966f;
    float spring_p2_radius = 0.05f, spring_p2_angle = 0.0f, spring_span = 0.0f;
    float hip_lower[2] = {-40.0f, -40.0f}, hip_upper[2] = {40.0f, 40.0f};
    float wheel_lower = -10.0f, wheel_upper = 10.0f;
};

struct ModelParameters
{
    LegParameters leg[2];
    float gravity = 9.78f, timestep = 0.001f;
    float supported_mass = 2.0f * 67.865f / 9.78f;
    float min_length = 0.16f, home_length = 0.24f, max_length = 0.35f;
};
} // namespace chassis
