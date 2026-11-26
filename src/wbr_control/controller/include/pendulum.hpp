#pragma once

#include "vmc.hpp"
#include "math.hpp"
#include "pid.hpp"
#include "slope.hpp"
#include "config_chassis.hpp"

namespace chassis
{

template <typename hiptype, typename wheeltype>
class Pendulum
{
protected:
    VMCsolver vmc;
    LegParameters model_;
    float gravity_;
    float timestep_;

    float prev_dlen;
    float prev_dalpha;
    bool reverse;

    hiptype*   joint1;
    hiptype*   joint4;
    wheeltype* wheel;

    float joint1_pos_init;
    float joint4_pos_init;

    float total_phi;
    float last_phi;
    float target_phi;
    bool  phi_init;

    int dir = 1;

    /* counters */
    uint32_t liftoff_count = 0, landing_count = 0, neutral_count = 0;

    constexpr static float dlen_stable_threshold = 0.10f;

public:

    Pendulum(bool _reverse, hiptype* _joint1, hiptype* _joint4, wheeltype* _wheel,
             const LegParameters& model = {}, float gravity = Numeric::Gravity, float timestep = 0.001f)
        : vmc(model), model_(model), gravity_(gravity), timestep_(timestep), joint1(_joint1), joint4(_joint4), wheel(_wheel)
    {
        this->reverse         = _reverse;
        this->prev_dlen       = 0.0f;
        this->prev_dalpha     = 0.0f;
        this->neutral_count   = 0;
        this->delta_init      = false;
        this->dlen            = 0.0f;
        this->joint1_pos_init = 0.0f;
        this->joint4_pos_init = 0.0f;
        this->flat            = false;
        this->neutral         = false;
        this->liftoff_count   = 0;
        this->landing_count   = 0;

        this->total_phi = 0.0f;
        this->last_phi  = 0.0f;
        this->phi_init  = false;
    }

    float phi;
    float dphi;
    float alpha;
    float dalpha;
    float alpha_eq;

    float len;
    float dlen;

    float N;
    float Fs;
    float Freal;
    float Treal;

    bool flat;
    bool neutral;
    bool delta_init = false;

    PID len_pd = PID(5000.0f, 0.0f, -1500.0f, 125.0f, 0.0f, PID_DVEL);
    PID phi_pd = PID(0.7f, 0.0f, 1.4f, 40.0f, 0.005f);

    SLOPE phi_updater = SLOPE(0.0f, 0.005f);

    void Solve(float _pitch, float _dpitch, float _az, float spring_force = Fspring)
    {
        float joint1_pos = this->joint1->motorFeedback.positionFdb;
        float joint4_pos = this->joint4->motorFeedback.positionFdb;
        float joint1_vel = this->joint1->motorFeedback.speedFdb;
        float joint4_vel = this->joint4->motorFeedback.speedFdb;
        float joint1_tor = this->joint1->motorFeedback.torqueFdb;
        float joint4_tor = this->joint4->motorFeedback.torqueFdb;

        float phi1  = this->reverse ? (PI - joint1_pos) : (PI + joint1_pos);
        float phi4  = this->reverse ? (-joint4_pos)     : (joint4_pos);
        float dphi1 = this->reverse ? (-joint1_vel)     : (joint1_vel);
        float dphi4 = this->reverse ? (-joint4_vel)     : (joint4_vel);
        joint1_tor  = this->reverse ? (-joint1_tor)     : (joint1_tor);
        joint4_tor  = this->reverse ? (-joint4_tor)     : (joint4_tor);

        this->vmc.Resolve(phi1, phi4, spring_force);

        float qdot[2] = {dphi1, dphi4};
        float xdot[2] = {0.0f, 0.0f};
        this->vmc.VMCVelCal(qdot, xdot);

        this->len  = this->vmc.GetLen();
        this->dlen = xdot[0];

        phi = this->vmc.GetPhi();
        this->dphi = xdot[1];

        if (!this->phi_init)
        {
            this->total_phi = phi;
            this->last_phi  = phi;
            this->phi_init  = true;
        }
        else
        {
            this->total_phi += LoopFloatConstrain(phi - this->last_phi, -PI, PI);
            this->last_phi = phi;
        }

        this->alpha    = Numeric::LoopFloatConstrain(phi - 0.5f*PI + _pitch, -PI, PI);
        this->dalpha   = this->dphi + _dpitch;
        this->alpha_eq = alpha_eq_coeff[0]
                       + alpha_eq_coeff[1] * this->len
                       + alpha_eq_coeff[2] * this->len * this->len;

        float Treal[2] = {joint1_tor, joint4_tor};
        float Trev[2]  = {0.0f, 0.0f};
        this->vmc.VMCRevCal(Trev, Treal);
        this->Freal = Trev[0];
        this->Treal = Trev[1];
        this->Fs = this->vmc.GetFs();
        float cos_alpha = std::cos(this->alpha);
        float sin_alpha = std::sin(this->alpha);
        float P  = (Trev[0]+this->Fs) * cos_alpha;
                //   + Trev[1] / this->len * sin_alpha;
        float ddlen   = this->dlen - this->prev_dlen;
        float ddalpha = this->dalpha - this->prev_dalpha;

        float Zw = (_az - gravity_)
                - ddlen * cos_alpha
                + 2.0f * this->dlen * this->dalpha * sin_alpha
                + this->len * ddalpha * sin_alpha
                + this->len * this->dalpha * this->dalpha * cos_alpha;

        this->N = P + model_.wheel_mass * gravity_ + model_.wheel_mass * Zw;

        this->neutral = Numeric::abs(this->alpha) < 0.5f;
        this->flat    = (2.5f <= phi && phi <= 3.1f);

        this->prev_dlen = this->dlen;
        this->prev_dalpha = this->dalpha;
    }

    void Relax()
    {
        this->neutral    = false;
        this->delta_init = false;
        this->neutral_count = 0;
        this->landing_count = 0;
        this->liftoff_count = 0;

        this->phi_init = false;

        this->joint1->KP = 0.0f; this->joint4->KP = 0.0f;
        this->joint1->KD = 0.0f; this->joint4->KD = 0.0f;
        this->joint1->speedSet  = 0.0f; this->joint1->torqueSet  = 0.0f;
        this->joint4->speedSet  = 0.0f; this->joint4->torqueSet  = 0.0f;
        this->wheel->currentSet = 0.0f;
        this->len_pd.Clear();
        this->phi_pd.Clear();
    }

    float PhiControl(float _phi, float _kp, float _kd, float _slope, bool positive)
    {
        if (!this->delta_init)
        {
            this->phi_updater.SetDefault(this->total_phi);
            this->phi_updater.SetPath(_slope * timestep_ / 0.001f);
            this->target_phi = _phi;
            while (this->target_phi - this->total_phi > PI)
                this->target_phi -= 2.0f * PI;

            while (this->target_phi - this->total_phi < -PI)
                this->target_phi += 2.0f * PI;

            if (positive && this->target_phi < this->total_phi)
                this->target_phi += 2.0f * PI;
            else if (!positive && this->target_phi > this->total_phi)
                this->target_phi -= 2.0f * PI;

            this->delta_init = true;
        }

        this->phi_pd.Tuning(_kp, 0.0f, _kd * 0.001f / timestep_);

        this->phi_pd.ref = this->phi_updater.UpdateVal(this->target_phi);
        this->phi_pd.fdb = this->total_phi;

        this->phi_pd.UpdateResult(this->dphi);

        return this->phi_pd.result;
    }

    float LenControl(float _ref)
    {
        this->len_pd.ref = _ref;
        this->len_pd.fdb = this->len;
        this->len_pd.UpdateResult(this->dlen);
        return this->len_pd.result;
    }

    void TorqueControl(float *_F, float _Tw)
    {
        float T[2] = {0.0f, 0.0f};
        this->vmc.VMCCal(_F, T);
        const float hip_sign = this->reverse ? -1.0f : 1.0f;
        const float wheel_sign = this->reverse ? 1.0f : -1.0f;
        this->joint1->torqueSet = Numeric::FloatConstrain(T[0] * hip_sign, model_.hip_lower[0], model_.hip_upper[0]);
        this->joint4->torqueSet = Numeric::FloatConstrain(T[1] * hip_sign, model_.hip_lower[1], model_.hip_upper[1]);
        this->wheel->currentSet = Numeric::FloatConstrain(_Tw * wheel_sign, model_.wheel_lower, model_.wheel_upper) * Tk_wheel;
    }
};

};
