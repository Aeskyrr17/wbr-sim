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
    LJoint1.motorFeedback = feedback.motors[0];
    LJoint4.motorFeedback = feedback.motors[1];
    LWheel.motorFeedback = feedback.motors[2];
    RJoint1.motorFeedback = feedback.motors[3];
    RJoint4.motorFeedback = feedback.motors[4];
    RWheel.motorFeedback = feedback.motors[5];
    ins.roll = feedback.roll / DegreeToRad;
    ins.gyro_r = feedback.gyro_r;
    std::copy(feedback.accel, feedback.accel + 3, ins.accel);
    const float pitch = feedback.pitch, dpitch = feedback.gyro_p, yaw = feedback.yaw,
                dyaw = feedback.gyro_y;
    const float wheel_velocity =
        (-LWheel.motorFeedback.speedFdb * model_.leg[0].wheel_radius +
         RWheel.motorFeedback.speedFdb * model_.leg[1].wheel_radius) * 0.5f;
    odom.Update(feedback.quaternion, feedback.accel, wheel_velocity, yaw);
    lpendulum.Solve(pitch, dpitch, odom.az, SpringCompensationForce);
    rpendulum.Solve(pitch, dpitch, odom.az, SpringCompensationForce);
    if (!std::isfinite(lpendulum.len) || !std::isfinite(rpendulum.len) ||
        !std::isfinite(lpendulum.dlen) || !std::isfinite(rpendulum.dlen) ||
        !std::isfinite(lpendulum.alpha) || !std::isfinite(rpendulum.alpha) ||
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
            pendulum_data.recovered = true;
        }
        first_tick_ = false;
    }
    cmd.v = command.velocity;
    cmd.dyaw = command.yaw_rate;
    cmd.len = command.length;
    cmd.move = command.move;
    cmd.spin = command.spin;
    cmd.ifjump = command.jump;
    cmd.gostair = command.stair;
    cmd.iffly = command.fly;
    // Port the position/yaw reference handling from TaskFunctions.cpp.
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
            held_yaw_ = yaw;
            maintained_yaw_ = true;
        }
        cmd.yaw = held_yaw_;
    }
    else
    {
        maintained_yaw_ = false;
        cmd.yaw = cmd.spin ? yaw : yaw + cmd.dyaw * model_.timestep;
    }
    const float observed[] = {odom.x, odom.v, yaw, dyaw, lpendulum.alpha, lpendulum.dalpha,
        rpendulum.alpha, rpendulum.dalpha, pitch, dpitch};
    std::copy(observed, observed + 10, observedX);
    const float N = lpendulum.N + rpendulum.N;
    const float support_force = model_.supported_mass * model_.gravity * 0.5f;
    if (!cmd.move)
    {
        chassis_state = RELAX;
    }
    else if (ins.accel[2] < 0 && chassis_state != RECOVER)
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
    const bool chassis_dead = false; // A simulated motor has no CAN timeout.
    // The switch below is the chassis control task from wbr_2026 TaskPendulum.cpp.
    switch (chassis_state)
    {

        case RELAX:
        {
            lpendulum.Relax();
            rpendulum.Relax();
            lpendulum.delta_init = false;
            rpendulum.delta_init = false;
            odom.Reset();
            target_len = model_.min_length;
            len_slope.SetDefault(lpendulum.len);
            if (ins.accel[2] < 0.0f)
            {
                pendulum_data.recovered = false;
            }
            else
            {
                pendulum_data.recovered = true;
            }
            pendulum_data.normal = false;
            Fl[0] = 0.0f;
            Fl[1] = 0.0f;
            Fr[0] = 0.0f;
            Fr[1] = 0.0f;
            Twl = 0.0f;
            Twr = 0.0f;
            if (cmd.move && !chassis_dead)
            {
                if (ins.accel[2] < 0.0f)
                {
                    chassis_state = RECOVER;
                }
                else
                {
                    chassis_state = FLATTEN;
                }
            }

            break;
        }

        case RECOVER:
        {
            odom.Reset();
            const bool imu_upright = (ins.accel[2] > 5.0f);
            const bool pitch_ok = (std::fabs(pitch) < 0.35f) && (std::fabs(dpitch) < 1.0f);
            if (imu_upright && pitch_ok)
            {
                lpendulum.Relax();
                rpendulum.Relax();
                pendulum_data.recovered = true;
                chassis_state = FLATTEN;
                break;
            }

            if (pitch > 0.0f)
            {
                Fl[1] = lpendulum.PhiControl(0, 20.0f, 10.0f, 0.005f, true);
                Fr[1] = rpendulum.PhiControl(0, 20.0f, 10.0f, 0.005f, true);

                const bool both_zero =
                    (std::fabs(lpendulum.phi) < 0.1f) && (std::fabs(rpendulum.phi) < 0.1f);

                if (both_zero)
                {
                    Fl[1] = -35.0f;
                    Fr[1] = 35.0f;
                }
            }
            else
            {
                Fl[1] = lpendulum.PhiControl(PI, 20.0f, 10.0f, 0.005f, false);
                Fr[1] = rpendulum.PhiControl(PI, 20.0f, 10.0f, 0.005f, false);

                const bool both_pi = (std::fabs(lpendulum.phi - PI) < 0.1f) &&
                                     (std::fabs(rpendulum.phi - PI) < 0.1f);

                if (both_pi)
                {
                    Fl[1] = 35.0f;
                    Fr[1] = -35.0f;
                }
            }

            Fl[0] = 0.0f;
            Fr[0] = 0.0f;
            Twl = 0.0f;
            Twr = 0.0f;

            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);

            break;
        }

        case FLATTEN:
        {
            pendulum_data.normal = true;
            pendulum_data.recovered = true;
            if ((lpendulum.phi >= 0.7f && lpendulum.phi <= 1.4f) &&
                (rpendulum.phi >= 0.7f && rpendulum.phi <= 1.4f))
            {
                chassis_state = NEUTRAL;
                break;
            }
            if (lpendulum.flat)
            {
                Fl[0] = 0.0f;
                Fl[1] = 0.0f;
                lpendulum.Relax();
                lpendulum.delta_init = false;
            }
            else
            {
                if (lpendulum.phi >= PI * 0.4f)
                {
                    Fl[1] = lpendulum.PhiControl(PI, 10.0f, 5.0f, 0.01f, true);
                }
                else
                {
                    Fl[1] = lpendulum.PhiControl(PI, 5.0f, 10.0f, 0.002f, false);
                }
            }

            if (rpendulum.flat)
            {
                Fr[0] = 0.0f;
                Fr[1] = 0.0f;
                rpendulum.Relax();
                rpendulum.delta_init = false;
            }
            else
            {
                if (rpendulum.phi >= PI * 0.4f)
                {
                    Fr[1] = rpendulum.PhiControl(PI, 10.0f, 5.0f, 0.01f, true);
                }
                else
                {
                    Fr[1] = rpendulum.PhiControl(PI, 5.0f, 10.0f, 0.002f, false);
                }
            }
            Fl[0] = 0.0f;
            Fr[0] = 0.0f;
            Twl = (cmd.v > 0.0f) ? 1.5f : 0.0f;
            Twr = (cmd.v > 0.0f) ? 1.5f : 0.0f;

            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);

            if (lpendulum.flat && rpendulum.flat)
            {
                odom.Reset();
                chassis_state = NEUTRAL;
            }
            break;
        }

        case NEUTRAL:
        {
            odom.Reset();
            Fl[0] =
                lpendulum.LenControl(lpendulum.len + (model_.min_length - lpendulum.len) * 0.6f) - lpendulum.Fs;
            Fr[0] =
                rpendulum.LenControl(rpendulum.len + (model_.min_length - rpendulum.len) * 0.6f) - rpendulum.Fs;
            if (lpendulum.phi >= PI * 0.45f)
            {
                Fl[1] = lpendulum.PhiControl(PI * 0.5f, 30.0f, 10.0f, 0.003f, false);
            }
            else
            {
                Fl[1] = lpendulum.PhiControl(PI * 0.5f, 30.0f, 10.0f, 0.003f, true);
            }
            if (rpendulum.phi >= PI * 0.45f)
            {
                Fr[1] = rpendulum.PhiControl(PI * 0.5f, 30.0f, 10.0f, 0.003f, false);
            }
            else
            {
                Fr[1] = rpendulum.PhiControl(PI * 0.5f, 30.0f, 10.0f, 0.003f, true);
            }
            if (cmd.v > 0.005f)
            {
                Twl = 1.5f;
                Twr = 1.5f;
            }
            else if (cmd.v < -0.005f)
            {
                Twl = -1.5f;
                Twr = -1.5f;
            }

            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);

            if (lpendulum.neutral && rpendulum.neutral)
            {
                chassis_state = NORMAL;
                lpendulum.delta_init = false;
                rpendulum.delta_init = false;
                target_len = model_.min_length;
                len_slope.SetDefault(lpendulum.len);
            }
            break;
        }

        case NORMAL:
        {
            /* [x, dx, yaw, dyaw, alphal, dalphal, alphar, dalphar, theta, dtheta] */
            refX[0] = cmd.x;
            refX[1] = cmd.v;
            refX[2] = cmd.yaw;
            refX[3] = cmd.dyaw;
            refX[4] = lpendulum.alpha_eq + 0.03f;
            refX[5] = 0.0f;
            refX[6] = rpendulum.alpha_eq + 0.03f;
            refX[7] = 0.0f;
            refX[8] = 0.0f;
            refX[9] = 0.0f;

            if ((lpendulum.len + rpendulum.len) * 0.5f > Lswitch)
            {
                lqr.lqr_type = LQR_HIGH;
                lqr.Update(lpendulum.len, rpendulum.len);
            }
            else
            {
                lqr.lqr_type = LQR_LOW;
                if (cmd.v == 0.0f)
                {
                    lqr.Update(lpendulum.len, rpendulum.len);
                }
                else
                {
                    lqr.Update(lpendulum.len, rpendulum.len);
                }
            }

            Twl = lqr.Tout[0];
            Twr = lqr.Tout[1];
            Fl[1] = lqr.Tout[2];
            Fr[1] = lqr.Tout[3];

            roll_pd.ref = 0.0f;
            roll_pd.fdb = ins.roll * DegreeToRad;
            roll_pd.UpdateResult(ins.gyro_r);

            if (cmd.gostair)
            {
                if (!going_stair)
                {
                    going_stair = true;
                }
                else
                {
                    target_len = model_.min_length;
                    going_stair = false;
                }
            }

            if (going_stair)
            {
                target_len = model_.max_length;
                if ((lpendulum.alpha - lpendulum.alpha_eq > 0.2f) &&
                    (rpendulum.alpha - rpendulum.alpha_eq > 0.2f))
                {
                    lpendulum.delta_init = false;
                    rpendulum.delta_init = false;
                    chassis_state = GOSTAIR;
                    going_stair = false;
                    airprotect_cnt = 0;
                }
            }

            if (cmd.ifjump)
            {
                chassis_state = JUMP;
                jump_stage = EXTENDING;
                jumpair_cnt = 0;
                airprotect_cnt = 0;
                maintain_yaw = yaw;
            }

            if (cmd.spin)
            {
                chassis_state = SPIN;
            }

            if (cmd.iffly)
            {
                if (!flying)
                {
                    flying = true;
                    target_len = FloatConstrain(Lfly, model_.min_length, model_.max_length);
                }
                else
                {
                    flying = false;
                    target_len = model_.min_length;
                }
            }

            if (!going_stair && !flying)
            {
                target_len = FloatConstrain(cmd.len, model_.min_length, model_.max_length);
            }

            cmd_len = len_slope.UpdateVal(target_len);

            Fl[0] = lpendulum.LenControl(cmd_len + roll_pd.result) + support_force - lpendulum.Fs;
            Fr[0] = rpendulum.LenControl(cmd_len - roll_pd.result) + support_force - rpendulum.Fs;

            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);

            airprotect_cnt++;
            if (airprotect_cnt * model_.timestep < 0.5f)
            {
                pendulum_data.normal = false;
            }
            else
            {
                pendulum_data.normal = true;
                len_slope.SetPath(0.27f * model_.timestep);
            }

            offground = (N < 0.0f) && (lpendulum.dlen > 0.05f) && (rpendulum.dlen > 0.05f) &&
                        (airprotect_cnt * model_.timestep > 0.5f);
            if (offground)
            {
                chassis_state = OFFGROUND;
            }

            if ((lpendulum.alpha - lpendulum.alpha_eq > 0.2f) &&
                (rpendulum.alpha - rpendulum.alpha_eq > 0.2f))
            {
                // chassis_state = RELAX;
                // lpendulum.delta_init = false;
                // rpendulum.delta_init = false;
                Fl[0] = lpendulum.LenControl(model_.min_length + roll_pd.result) + support_force - lpendulum.Fs;
                Fr[0] = rpendulum.LenControl(model_.min_length - roll_pd.result) + support_force - rpendulum.Fs;
                break;
            }

            lpendulum.len_pd.Tuning(lenpd_tuning.kp, lenpd_tuning.ki, lenpd_tuning.kd);
            rpendulum.len_pd.Tuning(lenpd_tuning.kp, lenpd_tuning.ki, lenpd_tuning.kd);
            break;
        }

        case OFFGROUND:
        {
            refX[0] = observedX[0];
            refX[1] = observedX[1];
            refX[2] = observedX[2];
            refX[3] = observedX[3];
            refX[4] = pitch;
            refX[5] = 0.0f;
            refX[6] = pitch;
            refX[7] = 0.0f;
            refX[8] = observedX[8];
            refX[9] = observedX[9];
            lqr.lqr_type = LQR_LOW;
            lqr.Update(lpendulum.len, rpendulum.len);

            Twl = 0.0f;
            Twr = 0.0f;
            Fl[1] = lqr.Tout[2] * 0.4f;
            Fr[1] = lqr.Tout[3] * 0.4f;
            Fl[0] = 0.0f;
            Fr[0] = 0.0f;
            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);

            landing_cnt++;

            if (flying)
            {
                landing =
                    (lpendulum.dlen < -0.05f) && (rpendulum.dlen < -0.05f) && (landing_cnt * model_.timestep > 0.1f);
            }
            else
            {
                landing = (lpendulum.dlen < -0.0f) && (rpendulum.dlen < -0.0f);
            }

            if (lpendulum.alpha >= 0.8f || rpendulum.alpha >= 0.8f)
            {
                chassis_state = RELAX;
                lpendulum.delta_init = false;
                rpendulum.delta_init = false;
                break;
            }

            if (landing)
            {
                landing_cnt = 0;
                airprotect_cnt = 0;
                chassis_state = NORMAL;
                just_offground = true;
                target_len = model_.min_length;
                len_slope.SetDefault(lpendulum.len);
                if (flying)
                {
                    len_slope.SetPath(0.6f * model_.timestep);
                }
                else
                {
                    len_slope.SetPath(0.9f * model_.timestep);
                }
                flying = false;
            }
            break;
        }

        case SPIN:
        {
            /* [x, dx, yaw, dyaw, alphal, dalphal, alphar, dalphar, theta, dtheta] */
            refX[0] = cmd.x;
            refX[1] = cmd.v;
            refX[2] = cmd.yaw;
            refX[3] = cmd.dyaw;
            refX[4] = lpendulum.alpha_eq - 0.03f;
            refX[5] = 0.0f;
            refX[6] = rpendulum.alpha_eq - 0.03f;
            refX[7] = 0.0f;
            refX[8] = 0.0f; // pitch_eq;
            refX[9] = 0.0f;

            lqr.lqr_type = LQR_SPIN;
            lqr.Update(lpendulum.len, rpendulum.len);

            Twl = lqr.Tout[0];
            Twr = lqr.Tout[1];
            Fl[1] = lqr.Tout[2];
            Fr[1] = lqr.Tout[3];

            roll_pd.ref = 0.0f;
            roll_pd.fdb = ins.roll * DegreeToRad;
            roll_pd.UpdateResult(ins.gyro_r);

            len_slope.SetPath(spin_len_amp * spin_len_omega * model_.timestep * 1.2f);
            cmd_len = len_slope.UpdateVal(cmd.len);

            Fl[0] = lpendulum.LenControl(cmd_len + roll_pd.result) + support_force - lpendulum.Fs;
            Fr[0] = rpendulum.LenControl(cmd_len - roll_pd.result) + support_force - rpendulum.Fs;

            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);

            if (!cmd.spin)
            {
                // odom.Reset();
                chassis_state = NORMAL;
            }

            lpendulum.len_pd.Tuning(lenpd_tuning.kp, lenpd_tuning.ki, lenpd_tuning.kd);
            rpendulum.len_pd.Tuning(lenpd_tuning.kp, lenpd_tuning.ki, lenpd_tuning.kd);
            break;
        }

        case GOSTAIR:
        {
            Twl = 0.0f;
            Twr = 0.0f;
            Fl[0] = 0.0f;
            Fl[1] = lpendulum.PhiControl(PI, 10.0f, 5.0f, 0.01f, true);
            Fr[0] = 0.0f;
            Fr[1] = rpendulum.PhiControl(PI, 10.0f, 5.0f, 0.01f, true);
            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);

            if (lpendulum.flat && rpendulum.flat)
            {
                chassis_state = NEUTRAL;
                lpendulum.delta_init = false;
                rpendulum.delta_init = false;
            }
            break;
        }

        case JUMP:
        {
            switch (jump_stage)
            {
                case DONT:
                {
                    chassis_state = NORMAL;
                    break;
                }

                case EXTENDING:
                {
                    refX[0] = 0.0f;
                    refX[1] = 0.0f;
                    refX[2] = maintain_yaw;
                    refX[3] = 0.0f;
                    refX[4] = lpendulum.alpha_eq;
                    refX[5] = 0.0f;
                    refX[6] = rpendulum.alpha_eq;
                    refX[7] = 0.0f;
                    refX[8] = 0.0f;
                    refX[9] = 0.0f;

                    lqr.lqr_type = LQR_LOW;
                    lqr.Update(lpendulum.len, rpendulum.len);

                    Twl = lqr.Tout[0];
                    Twr = lqr.Tout[1];
                    Fl[1] = lqr.Tout[2];
                    Fr[1] = lqr.Tout[3];
                    Fl[0] = 700.0f;
                    Fr[0] = 700.0f;

                    if (lpendulum.len >= 0.3f && rpendulum.len >= 0.3f)
                    {
                        jumpair_cnt = 0;
                        jump_stage = INAIR;
                    }

                    break;
                }

                case INAIR:
                {
                    odom.Reset();

                    jumpair_cnt++;

                    refX[0] = observedX[0];
                    refX[1] = observedX[1];
                    refX[2] = observedX[2];
                    refX[3] = observedX[3];
                    refX[4] = lpendulum.alpha_eq;
                    refX[5] = 0.0f;
                    refX[6] = rpendulum.alpha_eq;
                    refX[7] = 0.0f;
                    refX[8] = 0.0f;
                    refX[9] = 0.0f;
                    lqr.lqr_type = LQR_LOW;
                    lqr.Update(lpendulum.len, rpendulum.len);

                    Twl = 0.0f;
                    Twr = 0.0f;
                    Fl[1] = lqr.Tout[2] * 0.4f;
                    Fr[1] = lqr.Tout[3] * 0.4f;
                    Fl[0] = lpendulum.LenControl(model_.min_length) - lpendulum.Fs;
                    Fr[0] = rpendulum.LenControl(model_.min_length) - rpendulum.Fs;

                    if (jumpair_cnt * model_.timestep > 0.5f)
                    {
                        target_len = model_.min_length;
                        len_slope.SetDefault(lpendulum.len);
                        chassis_state = NORMAL;
                        jump_stage = DONT;
                    }

                    break;
                }

                default:
                    break;
            }

            lpendulum.TorqueControl(Fl, Twl);
            rpendulum.TorqueControl(Fr, Twr);
            break;
        }

        default:
            break;
    }

    Output out;
    out.torque = {LJoint1.torqueSet, LJoint4.torqueSet, LWheel.currentSet / Tk_wheel,
        RJoint1.torqueSet, RJoint4.torqueSet, RWheel.currentSet / Tk_wheel};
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
    return out;
}
} // namespace chassis
