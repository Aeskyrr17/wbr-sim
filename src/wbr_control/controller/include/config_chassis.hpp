#pragma once
#include <cstdint>

#ifndef DEBUG
#define DEBUG
#endif

#define JUMP_UP

#define TOF_DATA_SIZE 9

typedef enum
{
    DONT,
    EXTENDING,
    INAIR,
    LANDING
} jump_stage_e;

typedef enum
{
    NONE,
    AIR,
    AIRLAND
} air_stage_e;

typedef enum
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
} chassis_state_e;

#pragma pack(push, 1)

struct tof_data_t
{
    uint8_t header[2];
    uint16_t distance;
    uint16_t strength;
    uint16_t temp_raw;
    uint8_t check_sum;
};

#pragma pack(pop)

namespace chassis
{

constexpr float L1 = 0.220f;
constexpr float L2 = 0.260f;
constexpr float Lnormal = 0.16f;
constexpr float Lmin = 0.16f;
constexpr float Lmid = 0.25f;
constexpr float Lmax = 0.35f;
constexpr float Lfly = 0.25f;
constexpr float Lqr_len_resolution = 0.01f;
constexpr float Lswitch = 0.25f;

constexpr float Rwheel = 0.06f;
constexpr float Mwheel = 0.21f;
constexpr float Dwheel = 0.43f;
constexpr float Mbody = 14.0f;

constexpr float Tk_wheel = 1400.0f;
constexpr float Thip_max = 40.0f;
constexpr float Twheel_max = 10.0f;

// Fixed tendon force used for controller compensation.
constexpr float SpringCompensationForce = 430.0f;
constexpr float Fspring = SpringCompensationForce;
constexpr float Dspring1 = 0.03f;
constexpr float Dspring2 = 0.05f;
constexpr float Ang_spring = 0.2164f;

constexpr float spin_len_amp = 0.08f;
constexpr float spin_len_omega = 2.94395f; // 2*pi/3 rad/s, 周期约 3s

constexpr float Gff = 67.865f;

constexpr float Nliftoff = 5.0f;
constexpr float Nlanding = 30.0f;

constexpr float pitch_eq = 0.005f;
constexpr float alpha_eq_coeff[3] = {0.280918f, -1.101757f, 1.232768f};

constexpr float imu_offset_x = 0.2f;

constexpr float yaw_offset1 = -2.54257321f;
constexpr float yaw_offset2 = 0.599019443f;

// Defaults reproduce the firmware when the controller is used independently.
// The simulator replaces model-derived values with those read from MJCF.
struct LegParameters
{
    float link1 = L1, link2 = L2;
    float wheel_radius = Rwheel, wheel_mass = Mwheel;
    float spring_p1_radius = Dspring1;
    float spring_p1_angle = Ang_spring - 1.5707963267948966f;
    float spring_p2_radius = Dspring2, spring_p2_angle = 0.0f, spring_span = 0.0f;
    float hip_lower[2] = {-Thip_max, -Thip_max}, hip_upper[2] = {Thip_max, Thip_max};
    float wheel_lower = -Twheel_max, wheel_upper = Twheel_max;
};

struct ModelParameters
{
    LegParameters leg[2];
    float gravity = 9.78f, timestep = 0.001f;
    float supported_mass = 2.0f * Gff / 9.78f;
    float min_length = Lmin, home_length = 0.24f, max_length = Lmax;
};

}; // namespace chassis
