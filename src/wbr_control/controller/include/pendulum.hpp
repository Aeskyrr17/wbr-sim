#pragma once

#include "vmc.hpp"
#include "math.hpp"
#include "pid.hpp"
#include "slope.hpp"
#include "config_chassis.hpp"

namespace chassis
{

struct MotorFeedback
{
    float positionFdb = 0, speedFdb = 0, torqueFdb = 0;
};

struct SimMotor
{
    MotorFeedback motorFeedback;
    float torqueSet = 0;
};

class Pendulum
{
    VMCsolver vmc;
    LegParameters model_;
    float gravity_;
    float timestep_;
    bool reverse = false;

    SimMotor* joint1 = nullptr;
    SimMotor* joint4 = nullptr;
    SimMotor* wheel = nullptr;

    float prev_dlen = 0.0f;
    float prev_dalpha = 0.0f;
    float total_phi = 0.0f;
    float last_phi = 0.0f;
    float target_phi = 0.0f;
    bool phi_init = false;

public:
    Pendulum(bool reverse, SimMotor* joint1, SimMotor* joint4, SimMotor* wheel,
        const LegParameters& model = {}, float gravity = Numeric::Gravity, float timestep = 0.001f)
        : vmc(model), model_(model), gravity_(gravity), timestep_(timestep), reverse(reverse),
          joint1(joint1), joint4(joint4), wheel(wheel)
    {
    }

    float phi = 0.0f, dphi = 0.0f;
    float alpha = 0.0f, dalpha = 0.0f, alpha_eq = 0.0f;
    float len = 0.0f, dlen = 0.0f;
    float N = 0.0f, Fs = 0.0f;
    bool flat = false, neutral = false, delta_init = false;

    PID len_pd = PID(5000.0f, 0.0f, -1500.0f, 125.0f, 0.0f, PID_DVEL);
    PID phi_pd = PID(0.7f, 0.0f, 1.4f, 40.0f, 0.005f);
    SLOPE phi_updater = SLOPE(0.0f, 0.005f);

    void Solve(float pitch, float dpitch, float az, float spring_force = SpringCompensationForce)
    {
        const float j1_pos = joint1->motorFeedback.positionFdb;
        const float j4_pos = joint4->motorFeedback.positionFdb;
        const float j1_vel = joint1->motorFeedback.speedFdb;
        const float j4_vel = joint4->motorFeedback.speedFdb;
        const float j1_tor = reverse ? -joint1->motorFeedback.torqueFdb
                                     : joint1->motorFeedback.torqueFdb;
        const float j4_tor = reverse ? -joint4->motorFeedback.torqueFdb
                                     : joint4->motorFeedback.torqueFdb;

        const float phi1 = reverse ? (PI - j1_pos) : (PI + j1_pos);
        const float phi4 = reverse ? (-j4_pos) : j4_pos;
        const float qdot[2] = {reverse ? -j1_vel : j1_vel, reverse ? -j4_vel : j4_vel};
        float xdot[2]{};

        vmc.Resolve(phi1, phi4, spring_force);
        vmc.VMCVelCal(qdot, xdot);

        len = vmc.GetLen();
        dlen = xdot[0];
        phi = vmc.GetPhi();
        dphi = xdot[1];

        total_phi = phi_init ? total_phi + Numeric::LoopFloatConstrain(phi - last_phi, -PI, PI) : phi;
        last_phi = phi;
        phi_init = true;

        alpha = Numeric::LoopFloatConstrain(phi - 0.5f * PI + pitch, -PI, PI);
        dalpha = dphi + dpitch;
        alpha_eq = alpha_eq_coeff[0] + alpha_eq_coeff[1] * len + alpha_eq_coeff[2] * len * len;

        const float treal[2] = {j1_tor, j4_tor};
        float trev[2]{};
        vmc.VMCRevCal(trev, treal);
        Fs = vmc.GetFs();

        const float cos_alpha = std::cos(alpha);
        const float sin_alpha = std::sin(alpha);
        const float ddlen = dlen - prev_dlen;
        const float ddalpha = dalpha - prev_dalpha;
        const float zw = (az - gravity_) - ddlen * cos_alpha + 2.0f * dlen * dalpha * sin_alpha +
                         len * ddalpha * sin_alpha + len * dalpha * dalpha * cos_alpha;
        N = (trev[0] + Fs) * cos_alpha + model_.wheel_mass * (gravity_ + zw);

        neutral = Numeric::abs(alpha) < 0.5f;
        flat = (2.5f <= phi && phi <= 3.1f);
        prev_dlen = dlen;
        prev_dalpha = dalpha;
    }

    void Relax()
    {
        neutral = false;
        delta_init = false;
        phi_init = false;
        joint1->torqueSet = 0.0f;
        joint4->torqueSet = 0.0f;
        wheel->torqueSet = 0.0f;
        len_pd.Clear();
        phi_pd.Clear();
    }

    float PhiControl(float target, float kp, float kd, float slope, bool positive)
    {
        if (!delta_init)
        {
            phi_updater.SetDefault(total_phi);
            phi_updater.SetPath(slope * timestep_ / 0.001f);
            target_phi = total_phi + Numeric::LoopFloatConstrain(target - total_phi, -PI, PI);
            if (positive && target_phi < total_phi)
            {
                target_phi += 2.0f * PI;
            }
            else if (!positive && target_phi > total_phi)
            {
                target_phi -= 2.0f * PI;
            }
            delta_init = true;
        }
        phi_pd.Tuning(kp, 0.0f, kd * 0.001f / timestep_);
        phi_pd.ref = phi_updater.UpdateVal(target_phi);
        phi_pd.fdb = total_phi;
        phi_pd.UpdateResult(dphi);
        return phi_pd.result;
    }

    float LenControl(float ref)
    {
        len_pd.ref = ref;
        len_pd.fdb = len;
        len_pd.UpdateResult(dlen);
        return len_pd.result;
    }

    void TorqueControl(const float* F, float Tw)
    {
        float T[2]{};
        vmc.VMCCal(F, T);
        const float hip_sign = reverse ? -1.0f : 1.0f;
        const float wheel_sign = reverse ? 1.0f : -1.0f;
        joint1->torqueSet =
            Numeric::FloatConstrain(T[0] * hip_sign, model_.hip_lower[0], model_.hip_upper[0]);
        joint4->torqueSet =
            Numeric::FloatConstrain(T[1] * hip_sign, model_.hip_lower[1], model_.hip_upper[1]);
        wheel->torqueSet =
            Numeric::FloatConstrain(Tw * wheel_sign, model_.wheel_lower, model_.wheel_upper);
    }
};

} // namespace chassis
