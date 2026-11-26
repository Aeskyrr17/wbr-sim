#include "controller.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace Numeric;

namespace chassis
{
Controller::Controller(bool start_balanced, const ModelParameters& model)
    : model_(model), start_balanced_(start_balanced)
{
    target_len = cmd_len = model_.min_length;
    lqr.ConfigureLimits(model_);
}

Output Controller::Update(const Feedback& feedback, const Command& command)
{
    UpdateEstimation(feedback);
    PreprocessCommand(feedback, command);

    if (!cmd.move)
    {
        chassis_state = RELAX;
    }
    else if (feedback.accel[2] < 0 && chassis_state != RECOVER)
    {
        if ((++flipover_cnt) * model_.timestep > 1.0f)
        {
            lpendulum.delta_init = rpendulum.delta_init = false;
            chassis_state = RELAX;
            flipover_cnt = 0;
        }
    }
    else
    {
        flipover_cnt = 0;
    }

    switch (chassis_state)
    {
        case RELAX:
            StepRelax(feedback);
            break;
        case RECOVER:
            StepRecover(feedback);
            break;
        case FLATTEN:
            StepFlatten();
            break;
        case NEUTRAL:
            StepNeutral();
            break;
        case NORMAL:
            StepNormal(feedback);
            break;
        case OFFGROUND:
            StepOffground(feedback);
            break;
        case SPIN:
            StepSpin(feedback);
            break;
        case GOSTAIR:
            StepGostair();
            break;
        case JUMP:
            StepJump(feedback);
            break;
        default:
            break;
    }

    Output out;
    out.torque = {LJoint1.torqueSet, LJoint4.torqueSet, LWheel.torqueSet, RJoint1.torqueSet,
        RJoint4.torqueSet, RWheel.torqueSet};
    for (float torque : out.torque)
    {
        if (!std::isfinite(torque))
        {
            throw std::runtime_error("Invalid controller torque");
        }
    }
    out.x = odom.x;
    out.velocity = odom.v;
    out.left_length = lpendulum.len;
    out.right_length = rpendulum.len;
    out.left_alpha = lpendulum.alpha;
    out.right_alpha = rpendulum.alpha;
    out.state = chassis_state;
    out.jump_preparing = jump_pending_;
    return out;
}

void Controller::UpdateEstimation(const Feedback& feedback)
{
    LJoint1.motorFeedback = feedback.motors[0];
    LJoint4.motorFeedback = feedback.motors[1];
    LWheel.motorFeedback = feedback.motors[2];
    RJoint1.motorFeedback = feedback.motors[3];
    RJoint4.motorFeedback = feedback.motors[4];
    RWheel.motorFeedback = feedback.motors[5];

    const float wheel_velocity = (-LWheel.motorFeedback.speedFdb * model_.leg[0].wheel_radius +
                                     RWheel.motorFeedback.speedFdb * model_.leg[1].wheel_radius) *
                                 0.5f;
    odom.Update(feedback.quaternion, feedback.accel, wheel_velocity, feedback.yaw);
    lpendulum.Solve(feedback.pitch, feedback.gyro_p, odom.az, SpringCompensationForce);
    rpendulum.Solve(feedback.pitch, feedback.gyro_p, odom.az, SpringCompensationForce);

    if (!std::isfinite(lpendulum.len) || !std::isfinite(rpendulum.len) ||
        !std::isfinite(lpendulum.Fs) || !std::isfinite(rpendulum.Fs) || lpendulum.len < 0.04f ||
        rpendulum.len < 0.04f)
    {
        throw std::runtime_error("Invalid or singular leg geometry");
    }

    if (first_tick_)
    {
        if (start_balanced_)
        {
            chassis_state = NORMAL;
            len_slope.SetDefault(lpendulum.len);
        }
        first_tick_ = false;
    }
}

void Controller::PreprocessCommand(const Feedback& feedback, const Command& command)
{
    cmd.v = command.velocity;
    cmd.dyaw = command.yaw_rate;
    cmd.len = command.length;
    cmd.move = command.move;
    if (command.cancel_jump || !command.move)
    {
        jump_pending_ = false;
        jump_ready_time_ = 0;
    }
    if (command.jump && command.move && (chassis_state == NORMAL || chassis_state == SPIN))
    {
        jump_pending_ = true;
        jump_ready_time_ = 0;
    }
    cmd.spin = command.spin && !jump_pending_ && chassis_state != JUMP;
    cmd.ifjump = false;
    cmd.gostair = command.stair;
    cmd.iffly = command.fly;

    const float yaw_step = spin_rate_acceleration * model_.timestep;
    if (!command.move)
    {
        spin_yaw_rate_ = 0;
        spin_braking_ = false;
    }
    else if (cmd.spin && (chassis_state == NORMAL || chassis_state == SPIN))
    {
        spin_yaw_rate_ += std::clamp(command.yaw_rate - spin_yaw_rate_, -yaw_step, yaw_step);
        spin_braking_ = true;
        cmd.dyaw = spin_yaw_rate_;
        cmd.v = 0;
    }
    else if (!cmd.spin && spin_braking_)
    {
        spin_yaw_rate_ += std::clamp(-spin_yaw_rate_, -yaw_step, yaw_step);
        if (std::fabs(spin_yaw_rate_) > 1.0f)
        {
            cmd.dyaw = spin_yaw_rate_;
            cmd.v = 0;
        }
        else
        {
            spin_yaw_rate_ = 0;
            spin_braking_ = false;
        }
    }

    const float leg_range = model_.max_length - model_.min_length;
    const float crouch_length = model_.min_length + 0.12f * leg_range;
    const float post_land_length = model_.min_length + 0.35f * leg_range;
    if (jump_recovery_time_ > 0 && !jump_pending_)
    {
        cmd.len = std::max(cmd.len, post_land_length);
        jump_recovery_time_ = std::max(0.0f, jump_recovery_time_ - model_.timestep);
    }
    if (jump_pending_)
    {
        cmd.len = crouch_length;
        cmd.v = 0;
        if (!spin_braking_)
        {
            cmd.dyaw = 0;
        }
        const bool ready = chassis_state == NORMAL && !spin_braking_ &&
            feedback.wheel_contact[0] && feedback.wheel_contact[1] &&
            std::fabs(feedback.gyro_y) < 0.5f && std::fabs(feedback.pitch) < 0.2f &&
            std::fabs(feedback.gyro_p) < 1.2f &&
            lpendulum.len < model_.min_length + 0.26f * leg_range &&
            rpendulum.len < model_.min_length + 0.26f * leg_range &&
            std::fabs(lpendulum.dlen) < 0.30f && std::fabs(rpendulum.dlen) < 0.30f;
        jump_ready_time_ = ready ? jump_ready_time_ + model_.timestep : 0;
        if (jump_ready_time_ >= 0.04f)
        {
            cmd.ifjump = true;
            jump_pending_ = false;
            jump_ready_time_ = 0;
        }
    }

    if (std::fabs(cmd.v) < 0.005f && std::fabs(cmd.v - odom.v) < 0.3f)
    {
        if (!maintained_x_)
        {
            held_x_ = odom.x;
            maintained_x_ = true;
        }
        cmd.x = held_x_;
    }
    else
    {
        maintained_x_ = false;
        cmd.x = odom.x + cmd.v * model_.timestep;
    }

    if (std::fabs(cmd.dyaw) < 0.002f)
    {
        if (!maintained_yaw_)
        {
            held_yaw_ = feedback.yaw;
            maintained_yaw_ = true;
        }
        cmd.yaw = held_yaw_;
    }
    else
    {
        maintained_yaw_ = false;
        cmd.yaw = cmd.spin ? feedback.yaw : feedback.yaw + cmd.dyaw * model_.timestep;
    }

    const float observed[] = {odom.x, odom.v, feedback.yaw, feedback.gyro_y, lpendulum.alpha,
        lpendulum.dalpha, rpendulum.alpha, rpendulum.dalpha, feedback.pitch, feedback.gyro_p};
    std::copy(observed, observed + 10, observedX);
}

void Controller::StepRelax(const Feedback& feedback)
{
    lpendulum.Relax();
    rpendulum.Relax();
    odom.Reset();
    target_len = model_.min_length;
    len_slope.SetDefault(lpendulum.len);
    Fl[0] = Fl[1] = Fr[0] = Fr[1] = 0.0f;
    Twl = Twr = 0.0f;
    if (cmd.move)
    {
        chassis_state = (feedback.accel[2] < 0.0f) ? RECOVER : FLATTEN;
    }
}

void Controller::StepRecover(const Feedback& feedback)
{
    odom.Reset();
    if (feedback.accel[2] > 5.0f && std::fabs(feedback.pitch) < 0.35f &&
        std::fabs(feedback.gyro_p) < 1.0f)
    {
        lpendulum.Relax();
        rpendulum.Relax();
        chassis_state = FLATTEN;
        return;
    }

    const bool positive_pitch = feedback.pitch > 0.0f;
    const float target_phi = positive_pitch ? 0.0f : PI;
    Fl[1] = lpendulum.PhiControl(target_phi, 20.0f, 10.0f, 0.005f, positive_pitch);
    Fr[1] = rpendulum.PhiControl(target_phi, 20.0f, 10.0f, 0.005f, positive_pitch);
    if (std::fabs(lpendulum.phi - target_phi) < 0.1f &&
        std::fabs(rpendulum.phi - target_phi) < 0.1f)
    {
        Fl[1] = positive_pitch ? -35.0f : 35.0f;
        Fr[1] = -Fl[1];
    }

    Fl[0] = Fr[0] = 0.0f;
    Twl = Twr = 0.0f;
    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);
}

void Controller::StepFlatten()
{
    if (lpendulum.phi >= 0.7f && lpendulum.phi <= 1.4f && rpendulum.phi >= 0.7f &&
        rpendulum.phi <= 1.4f)
    {
        chassis_state = NEUTRAL;
        return;
    }

    auto flatten_leg = [](Pendulum& leg, float (&force)[2])
    {
        if (leg.flat)
        {
            force[0] = force[1] = 0.0f;
            leg.Relax();
            leg.delta_init = false;
        }
        else if (leg.phi >= PI * 0.4f)
        {
            force[1] = leg.PhiControl(PI, 10.0f, 5.0f, 0.01f, true);
        }
        else
        {
            force[1] = leg.PhiControl(PI, 5.0f, 10.0f, 0.002f, false);
        }
    };
    flatten_leg(lpendulum, Fl);
    flatten_leg(rpendulum, Fr);

    Fl[0] = Fr[0] = 0.0f;
    Twl = Twr = (cmd.v > 0.0f) ? 1.5f : 0.0f;
    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);

    if (lpendulum.flat && rpendulum.flat)
    {
        odom.Reset();
        chassis_state = NEUTRAL;
    }
}

void Controller::StepNeutral()
{
    odom.Reset();
    Fl[0] = lpendulum.LenControl(lpendulum.len + (model_.min_length - lpendulum.len) * 0.6f) -
            lpendulum.Fs;
    Fr[0] = rpendulum.LenControl(rpendulum.len + (model_.min_length - rpendulum.len) * 0.6f) -
            rpendulum.Fs;
    Fl[1] = lpendulum.PhiControl(PI * 0.5f, 30.0f, 10.0f, 0.003f, lpendulum.phi < PI * 0.45f);
    Fr[1] = rpendulum.PhiControl(PI * 0.5f, 30.0f, 10.0f, 0.003f, rpendulum.phi < PI * 0.45f);
    if (cmd.v > 0.005f)
    {
        Twl = Twr = 1.5f;
    }
    else if (cmd.v < -0.005f)
    {
        Twl = Twr = -1.5f;
    }
    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);

    if (lpendulum.neutral && rpendulum.neutral)
    {
        chassis_state = NORMAL;
        lpendulum.delta_init = rpendulum.delta_init = false;
        target_len = model_.min_length;
        len_slope.SetDefault(lpendulum.len);
    }
}

void Controller::StepNormal(const Feedback& feedback)
{
    const lqr_mode_e mode = ((lpendulum.len + rpendulum.len) * 0.5f > Lswitch) ? LQR_HIGH : LQR_LOW;
    SolveLqr(mode, cmd.x, cmd.v, cmd.yaw, cmd.dyaw, lpendulum.alpha_eq + 0.03f,
        rpendulum.alpha_eq + 0.03f);

    if (cmd.gostair)
    {
        going_stair = !going_stair;
        if (!going_stair)
        {
            target_len = model_.min_length;
        }
    }
    if (going_stair)
    {
        target_len = model_.max_length;
        if (lpendulum.alpha - lpendulum.alpha_eq > 0.2f &&
            rpendulum.alpha - rpendulum.alpha_eq > 0.2f)
        {
            lpendulum.delta_init = rpendulum.delta_init = false;
            chassis_state = GOSTAIR;
            going_stair = false;
            airprotect_cnt = 0;
        }
    }

    if (cmd.ifjump)
    {
        chassis_state = JUMP;
        jump_stage = EXTENDING;
        jumpair_cnt = airprotect_cnt = 0;
        maintain_yaw = feedback.yaw;
        jump_x_ = odom.x;
        jump_airborne_ = false;
        jump_airborne_time_ = jump_landing_time_ = 0;
        len_slope.SetPath(0.27f * model_.timestep);
    }
    if (cmd.spin)
    {
        chassis_state = SPIN;
    }
    if (cmd.iffly)
    {
        flying = !flying;
        target_len =
            flying ? FloatConstrain(Lfly, model_.min_length, model_.max_length) : model_.min_length;
    }
    if (!going_stair && !flying)
    {
        target_len = FloatConstrain(cmd.len, model_.min_length, model_.max_length);
    }

    if (jump_pending_)
    {
        len_slope.SetPath(0.8f * model_.timestep);
    }
    ApplyLengthAndRoll(target_len, feedback);
    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);

    airprotect_cnt++;
    if (!jump_pending_ && airprotect_cnt * model_.timestep >= 0.5f)
    {
        len_slope.SetPath(0.27f * model_.timestep);
    }

    if ((lpendulum.N + rpendulum.N < 0.0f) && lpendulum.dlen > 0.05f && rpendulum.dlen > 0.05f &&
        airprotect_cnt * model_.timestep > 0.5f)
    {
        chassis_state = OFFGROUND;
    }
    if (lpendulum.alpha - lpendulum.alpha_eq > 0.2f &&
        rpendulum.alpha - rpendulum.alpha_eq > 0.2f)
    {
        return;
    }

    lpendulum.len_pd.Tuning(2000, 0, -400);
    rpendulum.len_pd.Tuning(2000, 0, -400);
}

void Controller::StepOffground(const Feedback& feedback)
{
    SolveLqr(LQR_LOW, observedX[0], observedX[1], observedX[2], observedX[3], feedback.pitch,
        feedback.pitch);
    refX[8] = observedX[8];
    refX[9] = observedX[9];

    Twl = Twr = 0.0f;
    Fl[1] *= 0.4f;
    Fr[1] *= 0.4f;
    Fl[0] = Fr[0] = 0.0f;
    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);

    landing_cnt++;
    const bool landed = flying
                            ? (lpendulum.dlen < -0.05f && rpendulum.dlen < -0.05f &&
                                  landing_cnt * model_.timestep > 0.1f)
                            : (lpendulum.dlen < 0.0f && rpendulum.dlen < 0.0f);

    if (lpendulum.alpha >= 0.8f || rpendulum.alpha >= 0.8f)
    {
        chassis_state = RELAX;
        lpendulum.delta_init = rpendulum.delta_init = false;
        return;
    }
    if (landed)
    {
        landing_cnt = airprotect_cnt = 0;
        chassis_state = NORMAL;
        target_len = model_.min_length;
        len_slope.SetDefault(lpendulum.len);
        len_slope.SetPath((flying ? 0.6f : 0.9f) * model_.timestep);
        flying = false;
    }
}

void Controller::StepSpin(const Feedback& feedback)
{
    SolveLqr(LQR_SPIN, cmd.x, cmd.v, cmd.yaw, cmd.dyaw, lpendulum.alpha_eq - 0.03f,
        rpendulum.alpha_eq - 0.03f);

    len_slope.SetPath(spin_len_amp * spin_len_omega * model_.timestep * 1.2f);
    ApplyLengthAndRoll(cmd.len, feedback);
    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);

    if (!cmd.spin)
    {
        chassis_state = NORMAL;
    }
    lpendulum.len_pd.Tuning(2000, 0, -400);
    rpendulum.len_pd.Tuning(2000, 0, -400);
}

void Controller::StepGostair()
{
    Twl = Twr = 0.0f;
    Fl[0] = Fr[0] = 0.0f;
    Fl[1] = lpendulum.PhiControl(PI, 10.0f, 5.0f, 0.01f, true);
    Fr[1] = rpendulum.PhiControl(PI, 10.0f, 5.0f, 0.01f, true);
    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);

    if (lpendulum.flat && rpendulum.flat)
    {
        chassis_state = NEUTRAL;
        lpendulum.delta_init = rpendulum.delta_init = false;
    }
}

void Controller::StepJump(const Feedback& feedback)
{
    const float range = model_.max_length - model_.min_length;
    if (jump_stage == DONT)
    {
        chassis_state = NORMAL;
    }
    else if (jump_stage == EXTENDING)
    {
        SolveLqr(LQR_LOW, jump_x_, 0.0f, maintain_yaw, 0.0f, lpendulum.alpha_eq + 0.20f,
            rpendulum.alpha_eq + 0.20f);
        Fl[0] = Fr[0] = 800.0f;
        jumpair_cnt++;

        const float extend_length = model_.min_length + 0.85f * range;
        if ((lpendulum.len >= extend_length && rpendulum.len >= extend_length) ||
            jumpair_cnt * model_.timestep > 0.35f)
        {
            jumpair_cnt = 0;
            jump_stage = INAIR;
        }
    }
    else if (jump_stage == INAIR)
    {
        odom.Reset();
        maintained_x_ = false;
        jumpair_cnt++;

        SolveLqr(LQR_LOW, observedX[0], observedX[1], observedX[2], observedX[3], 0.0f, 0.0f);
        refX[8] = observedX[8];
        refX[9] = observedX[9];
        lqr.Update(lpendulum.len, rpendulum.len);
        Twl = Twr = 0.0f;
        Fl[1] = lqr.Tout[2] * 0.4f;
        Fr[1] = lqr.Tout[3] * 0.4f;

        const float target_inair = (jump_airborne_time_ < 0.22f)
                                       ? (model_.min_length + 0.10f * range)
                                       : (model_.min_length + 0.52f * range);
        Fl[0] = std::clamp(3000.0f * (target_inair - lpendulum.len) - 180.0f * lpendulum.dlen,
                    -350.0f, 150.0f) -
                lpendulum.Fs;
        Fr[0] = std::clamp(3000.0f * (target_inair - rpendulum.len) - 180.0f * rpendulum.dlen,
                    -350.0f, 150.0f) -
                rpendulum.Fs;

        if (!feedback.wheel_contact[0] && !feedback.wheel_contact[1])
        {
            jump_airborne_time_ += model_.timestep;
            jump_landing_time_ = 0;
            if (jump_airborne_time_ >= 0.01f)
            {
                jump_airborne_ = true;
            }
        }
        else if (jump_airborne_ && feedback.wheel_contact[0] && feedback.wheel_contact[1])
        {
            jump_landing_time_ += model_.timestep;
        }
        else
        {
            jump_airborne_time_ = jump_landing_time_ = 0;
        }

        if ((jump_airborne_ && jump_landing_time_ >= 0.01f) ||
            jumpair_cnt * model_.timestep > 0.8f)
        {
            target_len = model_.min_length;
            len_slope.SetDefault(lpendulum.len);
            len_slope.SetPath(0.4f * model_.timestep);
            chassis_state = NORMAL;
            jump_stage = DONT;
            jump_recovery_time_ = 0.6f;
        }
    }

    lpendulum.TorqueControl(Fl, Twl);
    rpendulum.TorqueControl(Fr, Twr);
}

void Controller::SolveLqr(lqr_mode_e mode, float x, float v, float yaw, float dyaw,
    float left_alpha, float right_alpha)
{
    refX[0] = x;
    refX[1] = v;
    refX[2] = yaw;
    refX[3] = dyaw;
    refX[4] = left_alpha;
    refX[5] = 0.0f;
    refX[6] = right_alpha;
    refX[7] = 0.0f;
    refX[8] = 0.0f;
    refX[9] = 0.0f;

    lqr.lqr_type = mode;
    lqr.Update(lpendulum.len, rpendulum.len);
    Twl = lqr.Tout[0];
    Twr = lqr.Tout[1];
    Fl[1] = lqr.Tout[2];
    Fr[1] = lqr.Tout[3];
}

void Controller::ApplyLengthAndRoll(float target_length, const Feedback& feedback)
{
    roll_pd.ref = 0.0f;
    roll_pd.fdb = feedback.roll;
    roll_pd.UpdateResult(feedback.gyro_r);

    cmd_len = len_slope.UpdateVal(target_length);
    const float support = model_.supported_mass * model_.gravity * 0.5f;
    Fl[0] = lpendulum.LenControl(cmd_len + roll_pd.result) + support - lpendulum.Fs;
    Fr[0] = rpendulum.LenControl(cmd_len - roll_pd.result) + support - rpendulum.Fs;
}
} // namespace chassis
