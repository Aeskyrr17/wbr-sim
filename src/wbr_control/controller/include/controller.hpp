#pragma once

#include <array>
#include "lqr.hpp"
#include "odometry.hpp"
#include "pendulum.hpp"

namespace chassis
{

// Motor positions and torques use the 2026 firmware's motor conventions.
struct Feedback
{
    std::array<MotorFeedback, 6> motors{};
    float quaternion[4]{1, 0, 0, 0}, accel[3]{};
    float roll = 0, pitch = 0, yaw = 0, gyro_r = 0, gyro_p = 0, gyro_y = 0;
    bool wheel_contact[2]{};
};

struct Command
{
    float velocity = 0, yaw_rate = 0, length = 0.24f;
    bool move = true, spin = false, jump = false, cancel_jump = false, stair = false, fly = false;
};

struct Output
{
    std::array<float, 6> torque{};
    float x = 0, velocity = 0, left_length = 0, right_length = 0, left_alpha = 0, right_alpha = 0;
    chassis_state_e state = RELAX;
    bool jump_preparing = false;
};

class Controller
{
public:
    // An already-upright MuJoCo keyframe can enter NORMAL without the hardware
    // recovery sequence. false runs the original RELAX -> FLATTEN -> NEUTRAL path.
    explicit Controller(bool start_balanced = true, const ModelParameters& model = {});
    Output Update(const Feedback& feedback, const Command& command);

private:
    struct Cmd
    {
        float x = 0, v = 0, yaw = 0, dyaw = 0, len = 0;
        bool move = false, spin = false, ifjump = false, gostair = false, iffly = false;
    } cmd;

    void UpdateEstimation(const Feedback& feedback);
    void PreprocessCommand(const Feedback& feedback, const Command& command);

    void StepRelax(const Feedback& feedback);
    void StepRecover(const Feedback& feedback);
    void StepFlatten();
    void StepNeutral();
    void StepNormal(const Feedback& feedback);
    void StepOffground(const Feedback& feedback);
    void StepSpin(const Feedback& feedback);
    void StepGostair();
    void StepJump(const Feedback& feedback);

    void SolveLqr(lqr_mode_e mode, float x, float v, float yaw, float dyaw, float left_alpha,
        float right_alpha);
    void ApplyLengthAndRoll(float target_length, const Feedback& feedback);

    ModelParameters model_;
    SimMotor LJoint1, LJoint4, LWheel, RJoint1, RJoint4, RWheel;
    Pendulum lpendulum{false, &LJoint1, &LJoint4, &LWheel, model_.leg[0], model_.gravity,
        model_.timestep};
    Pendulum rpendulum{true, &RJoint1, &RJoint4, &RWheel, model_.leg[1], model_.gravity,
        model_.timestep};
    Odometry odom{model_.timestep};
    float observedX[10]{}, refX[10]{};
    LQR lqr{refX, observedX};
    PID roll_pd{0.7f, 0.0001f * model_.timestep / 0.001f, 1.4f * 0.001f / model_.timestep, 0.05f,
        0.005f};
    SLOPE len_slope{model_.min_length, 0.2f * model_.timestep};
    chassis_state_e chassis_state = RELAX;
    jump_stage_e jump_stage = DONT;
    float target_len = 0, cmd_len = 0, Twl = 0, Twr = 0, Fl[2]{}, Fr[2]{}, maintain_yaw = 0;
    std::uint32_t jumpair_cnt = 0, airprotect_cnt = 0, landing_cnt = 0, flipover_cnt = 0;
    bool going_stair = false, flying = false;
    bool start_balanced_, first_tick_ = true, maintained_x_ = false, maintained_yaw_ = false;
    bool spin_braking_ = false, jump_pending_ = false, jump_airborne_ = false;
    float spin_yaw_rate_ = 0;
    float jump_ready_time_ = 0, jump_airborne_time_ = 0, jump_landing_time_ = 0;
    float jump_recovery_time_ = 0;
    float held_x_ = 0, held_yaw_ = 0, jump_x_ = 0;
};
} // namespace chassis
