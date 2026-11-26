#pragma once

#include "math.hpp"
#include "config_chassis.hpp"

namespace chassis
{
class VMCsolver
{
protected:
    LegParameters model_;
    float spring_force_ = SpringCompensationForce;

    /* Jacobian */
    float J_mat[4] = {0};
    float JT_mat[4] = {0};
    float JT_inv_mat[4] = {0};

    /* Joint1,4 Angles */
    float phi1 = 0.0f;
    float phi4 = 0.0f;

    /* Inverted Pendulum Length */
    float len = 0.0f;
    /* Inverted Pendulum Angle */
    float phi = PI / 2;
    /* C */
    float CoorC[2] = {0.0f, 0.0f};
    /* Joint2 Coordinates */
    float CoorB[2] = {0.0f, 0.0f};
    float U2 = 0.0f;
    /* Joint3 Coordinates */
    float CoorD[2] = {0.0f, 0.0f};
    float U3 = 0.0f;

    /* Spring Force */
    float Fs = 0.0f;

    void CalcSpringForce()
    {
        // ── P点（固定在L1上，随phi1转动）────────────────────────────
        float ang_P = phi1 + model_.spring_p1_angle;
        float Px = model_.spring_p1_radius * std::cos(ang_P);
        float Py = model_.spring_p1_radius * std::sin(ang_P);

        // ── Q点（B + d2沿phi2方向）──────────────────────────────────
        float cos1 = std::cos(phi1);
        float sin1 = std::sin(phi1);
        float cos2 = std::cos(U2 + model_.spring_p2_angle);
        float sin2 = std::sin(U2 + model_.spring_p2_angle);
        float Qx = model_.link1 * cos1 + model_.spring_p2_radius * cos2;
        float Qy = model_.link1 * sin1 + model_.spring_p2_radius * sin2;

        // ── 弹簧力向量（恒力）───────────────────────────────────────
        float dPQx = Qx - Px;
        float dPQy = Qy - Py;
        float ls = std::sqrt(dPQx * dPQx + dPQy * dPQy + model_.spring_span * model_.spring_span);
        if (ls < 1e-5f)
        {
            Fs = 0.0f;
            return;
        }

        float Fsx = spring_force_ * dPQx / ls;
        float Fsy = spring_force_ * dPQy / ls;

        // ── ∂phi2/∂phi_i ─────────────────────────────────────────────
        float s23 = std::sin(U2 - U3);
        if (std::fabs(s23) < 0.05f)
        {
            Fs = 0.0f;
            return;
        }

        float inv_L2s23 = 1.0f / (model_.link2 * s23);
        float dphi2_dphi1 = model_.link1 * std::sin(U3 - phi1) * inv_L2s23;
        float dphi2_dphi4 = model_.link1 * std::sin(phi4 - U3) * inv_L2s23;

        // ── ∂(Q-P)/∂phi_i ────────────────────────────────────────────
        // ∂P/∂phi1 = (-Dspring1*sin(ang_P), Dspring1*cos(ang_P)) = (Py, -Px)旋转
        // 注意ang_P = phi1 + const，所以∂ang_P/∂phi1 = 1
        float dPx_d1 = -model_.spring_p1_radius * std::sin(ang_P);
        float dPy_d1 = model_.spring_p1_radius * std::cos(ang_P);

        // ∂Q/∂phi1
        float dQx_d1 = -model_.link1 * sin1 - model_.spring_p2_radius * sin2 * dphi2_dphi1;
        float dQy_d1 = model_.link1 * cos1 + model_.spring_p2_radius * cos2 * dphi2_dphi1;

        // ∂Q/∂phi4（P不依赖phi4）
        float dQx_d4 = -model_.spring_p2_radius * sin2 * dphi2_dphi4;
        float dQy_d4 = model_.spring_p2_radius * cos2 * dphi2_dphi4;

        // ── 等效关节力矩 τ = Js^T * Fs ───────────────────────────────
        float ddx_d1 = dQx_d1 - dPx_d1; // ∂(Q-P)x/∂phi1
        float ddy_d1 = dQy_d1 - dPy_d1; // ∂(Q-P)y/∂phi1

        float tau_s1 = Fsx * ddx_d1 + Fsy * ddy_d1;
        float tau_s4 = Fsx * dQx_d4 + Fsy * dQy_d4; // ∂P/∂phi4=0

        // ── 映射到虚腿广义力 [F_eq, tau_p] ───────────────────────────
        Fs = JT_inv_mat[0] * tau_s1 + JT_inv_mat[1] * tau_s4;
        // Fs_tau = JT_inv_mat[2] * tau_s1 + JT_inv_mat[3] * tau_s4;
    }

public:
    explicit VMCsolver(const LegParameters& model = {}) : model_(model)
    {
    }

    void Resolve(float _phi1, float _phi4, float spring_force = SpringCompensationForce)
    {
        const float L1 = model_.link1, L2 = model_.link2;
        spring_force_ = spring_force;
        this->phi1 = _phi1;
        this->phi4 = _phi4;

        float SIN1 = std::sin(this->phi1);
        float COS1 = std::cos(this->phi1);
        float SIN4 = std::sin(this->phi4);
        float COS4 = std::cos(this->phi4);

        float xdb = L1 * (COS4 - COS1);
        float ydb = L1 * (SIN4 - SIN1);

        float A0 = 2 * L2 * xdb;
        float B0 = 2 * L2 * ydb;
        float C0 = xdb * xdb + ydb * ydb;

        /* 计算u2 */
        float u2t = 0.0f;
        u2t = std::atan2(B0 + std::sqrt(A0 * A0 + B0 * B0 - C0 * C0), A0 + C0);
        this->U2 = 2.0f * (u2t);

        /* 计算B坐标 */
        this->CoorB[0] = L1 * COS1;
        this->CoorB[1] = L1 * SIN1;

        /* 计算C坐标 */
        this->CoorC[0] = this->CoorB[0] + L2 * std::cos(this->U2);
        this->CoorC[1] = this->CoorB[1] + L2 * std::sin(this->U2);

        /* 计算D坐标 */
        this->CoorD[0] = L1 * COS4;
        this->CoorD[1] = L1 * SIN4;

        /* 计算u3 */
        float u3t;
        u3t = std::atan2(this->CoorD[1] - this->CoorC[1], this->CoorD[0] - this->CoorC[0]);
        this->U3 = PI + u3t;

        /* 计算倒立摆长度 */
        this->phi = std::atan2(this->CoorC[1], this->CoorC[0]);
        this->len = std::sqrt(this->CoorC[0] * this->CoorC[0] + this->CoorC[1] * this->CoorC[1]);

        /* 计算J与J^T*R*M */
        float sin32 = std::sin(this->U3 - this->U2);
        float sin12 = std::sin(this->phi1 - this->U2);
        float sin34 = std::sin(this->U3 - this->phi4);
        float cos03 = std::cos(this->phi - this->U3);
        float cos02 = std::cos(this->phi - this->U2);
        float sin03 = std::sin(this->phi - this->U3);
        float sin02 = std::sin(this->phi - this->U2);

        J_mat[0] = L1 * sin03 * sin12 / sin32;
        J_mat[1] = L1 * sin02 * sin34 / sin32;
        J_mat[2] = L1 * cos03 * sin12 / (sin32 * len);
        J_mat[3] = L1 * cos02 * sin34 / (sin32 * len);

        JT_mat[0] = L1 * sin03 * sin12 / sin32;
        JT_mat[1] = L1 * cos03 * sin12 / (sin32 * len);
        JT_mat[2] = L1 * sin02 * sin34 / sin32;
        JT_mat[3] = L1 * cos02 * sin34 / (sin32 * len);

        JT_inv_mat[0] = -cos02 / (sin12 * L1);
        JT_inv_mat[1] = cos03 / (sin34 * L1);
        JT_inv_mat[2] = sin02 * len / (sin12 * L1);
        JT_inv_mat[3] = -sin03 * len / (sin34 * L1);

        this->CalcSpringForce();
    }

    void VMCCal(const float* F, float* T) const
    {
        T[0] = this->JT_mat[0] * F[0] + this->JT_mat[1] * F[1];
        T[1] = this->JT_mat[2] * F[0] + this->JT_mat[3] * F[1];
    }

    void VMCRevCal(float* F, const float* T) const
    {
        F[0] = this->JT_inv_mat[0] * T[0] + this->JT_inv_mat[1] * T[1];
        F[1] = this->JT_inv_mat[2] * T[0] + this->JT_inv_mat[3] * T[1];
    }

    void VMCVelCal(const float* phi_dot, float* v_dot) const
    {
        v_dot[0] = this->J_mat[0] * phi_dot[0] + this->J_mat[1] * phi_dot[1];
        v_dot[1] = this->J_mat[2] * phi_dot[0] + this->J_mat[3] * phi_dot[1];
    }

    float GetLen() const
    {
        return len;
    }

    float GetPhi() const
    {
        return phi;
    }

    float GetPhi4() const
    {
        return phi4;
    }

    float GetPhi1() const
    {
        return phi1;
    }

    float GetFs() const
    {
        return Fs;
    }
};
} // namespace chassis
