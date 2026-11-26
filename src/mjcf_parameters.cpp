#include "mjcf_parameters.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
constexpr double pi = 3.14159265358979323846;

int find(const mjModel* m, mjtObj type, const std::string& name)
{
    const int result = mj_name2id(m, type, name.c_str());
    if (result < 0)
    {
        throw std::runtime_error("MJCF is missing required element: " + name);
    }
    return result;
}

void require(bool ok, const std::string& message)
{
    if (!ok)
    {
        throw std::runtime_error(message);
    }
}

bool identity(const mjtNum* quat)
{
    return std::abs(std::abs(quat[0]) - 1) < 1e-8 &&
           std::abs(quat[1]) + std::abs(quat[2]) + std::abs(quat[3]) < 1e-8;
}

void check_body(const mjModel* m, int child, int parent, const std::string& name)
{
    require(m->body_parentid[child] == parent && identity(m->body_quat + 4 * child),
        "Unsupported MJCF body hierarchy or body rotation: " + name);
}

double axis_y(const mjModel* m, int j, const std::string& name)
{
    const mjtNum* a = m->jnt_axis + 3 * j;
    const mjtNum* p = m->jnt_pos + 3 * j;
    require(m->jnt_type[j] == mjJNT_HINGE && std::abs(a[0]) + std::abs(a[2]) < 1e-7 &&
                std::abs(std::abs(a[1]) - 1) < 1e-7 &&
                std::abs(p[0]) + std::abs(p[1]) + std::abs(p[2]) < 1e-7,
        "Unsupported MJCF joint axis or anchor: " + name);
    return a[1] > 0 ? 1.0 : -1.0;
}

void intersect(double& lower, double& upper, double a, double b)
{
    lower = std::max(lower, std::min(a, b));
    upper = std::min(upper, std::max(a, b));
}

double wheel_collision_radius(const mjModel* m, int body, int joint)
{
    double result = 0;
    const mjtNum* axis = m->jnt_axis + 3 * joint;
    const mjtNum* pivot = m->jnt_pos + 3 * joint;
    for (int geom = 0; geom < m->ngeom; ++geom)
    {
        if (m->geom_bodyid[geom] != body || (!m->geom_contype[geom] && !m->geom_conaffinity[geom]))
        {
            continue;
        }
        if (m->geom_type[geom] == mjGEOM_MESH)
        {
            const int mesh = m->geom_dataid[geom];
            for (int i = 0; i < m->mesh_vertnum[mesh]; ++i)
            {
                const float* vertex = m->mesh_vert + 3 * (m->mesh_vertadr[mesh] + i);
                mjtNum source[3] = {vertex[0], vertex[1], vertex[2]}, rotated[3];
                mju_rotVecQuat(rotated, source, m->geom_quat + 4 * geom);
                double v[3];
                for (int k = 0; k < 3; ++k)
                {
                    v[k] = rotated[k] + m->geom_pos[3 * geom + k] - pivot[k];
                }
                const double axial = v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2];
                double r2 = 0;
                for (int k = 0; k < 3; ++k)
                {
                    r2 += (v[k] - axial * axis[k]) * (v[k] - axial * axis[k]);
                }
                result = std::max(result, std::sqrt(r2));
            }
        }
        else if (m->geom_type[geom] == mjGEOM_SPHERE)
        {
            result = std::max(result, static_cast<double>(m->geom_size[3 * geom]));
        }
        else
        {
            throw std::runtime_error("Unsupported wheel collision geometry for radius extraction");
        }
    }
    require(result > 0 && std::isfinite(result),
        "Cannot derive wheel radius from MJCF collision geometry");
    return result;
}

double leg_length(const mjData* d, int base, int hip, int wheel)
{
    mjtNum delta[3], local[3];
    mju_sub3(delta, d->xpos + 3 * wheel, d->xpos + 3 * hip);
    mju_mulMatTVec(local, d->xmat + 9 * base, delta, 3, 3);
    return std::hypot(local[0], local[2]);
}

void read_motor_parameters(const mjModel* m, const char* const (&names)[6], MjcfParameters& out,
    int (&joints)[6])
{
    for (int i = 0; i < 6; ++i)
    {
        const std::string name = std::string("robot/") + names[i];
        joints[i] = find(m, mjOBJ_JOINT, name);
        const int a = find(m, mjOBJ_ACTUATOR, name + "_actuator");
        const int j = joints[i];
        axis_y(m, j, name);
        require(m->actuator_trntype[a] == mjTRN_JOINT && m->actuator_trnid[2 * a] == j &&
                    m->actuator_gaintype[a] == mjGAIN_FIXED &&
                    m->actuator_biastype[a] == mjBIAS_NONE && m->actuator_dyntype[a] == mjDYN_NONE,
            "Motor must be a fixed-gain direct joint actuator: " + name);
        const double gear = m->actuator_gear[6 * a], gain = m->actuator_gainprm[mjNGAIN * a];
        require(std::isfinite(gear * gain) && std::abs(gear * gain) > 1e-12,
            "Invalid actuator gear/gain: " + name);
        out.torque_per_ctrl[i] = gear * gain;
        out.torque_per_force[i] = gear;
        double lower = -std::numeric_limits<double>::infinity(),
               upper = std::numeric_limits<double>::infinity();
        if (m->actuator_ctrllimited[a])
        {
            intersect(lower, upper, m->actuator_ctrlrange[2 * a] * gear * gain,
                m->actuator_ctrlrange[2 * a + 1] * gear * gain);
        }
        if (m->actuator_forcelimited[a])
        {
            intersect(lower, upper, m->actuator_forcerange[2 * a] * gear,
                m->actuator_forcerange[2 * a + 1] * gear);
        }
        if (m->jnt_actfrclimited[j])
        {
            intersect(lower, upper, m->jnt_actfrcrange[2 * j], m->jnt_actfrcrange[2 * j + 1]);
        }
        require(lower < upper && lower <= 0 && upper >= 0,
            "Invalid or incompatible MJCF motor limits: " + name);
        out.torque_lower[i] = lower;
        out.torque_upper[i] = upper;
    }
}

void validate_spring_tendon(const mjModel* m, int side, int site_p, int site_q)
{
    const std::string spring =
        "robot/" + std::string(side ? "right" : "left") + "_gas_spring_actuator";
    const int sa = find(m, mjOBJ_ACTUATOR, spring);
    require(m->actuator_trntype[sa] == mjTRN_TENDON,
        "Spring actuator must use tendon transmission: " + spring);
    const int tendon = m->actuator_trnid[2 * sa];
    require(tendon >= 0 && tendon < m->ntendon,
        "Invalid spring tendon transmission: " + spring);
    const int wrap = m->tendon_adr[tendon];
    require(m->tendon_num[tendon] == 2 && m->wrap_type[wrap] == mjWRAP_SITE &&
                m->wrap_type[wrap + 1] == mjWRAP_SITE && m->wrap_objid[wrap] == site_p &&
                m->wrap_objid[wrap + 1] == site_q,
        "Spring tendon must connect the two named sites directly: " + spring);
    require(m->tendon_stiffness[tendon] == 0 && m->tendon_damping[tendon] == 0 &&
                !m->tendon_actfrclimited[tendon],
        "Additional passive or tendon-level spring forces are not supported: " + spring);
    for (int k = 0; k < mjNPOLY; ++k)
    {
        require(m->tendon_stiffnesspoly[mjNPOLY * tendon + k] == 0 &&
                    m->tendon_dampingpoly[mjNPOLY * tendon + k] == 0,
            "Nonlinear passive spring forces are not supported: " + spring);
    }
    require(std::isfinite(m->actuator_gear[6 * sa]), "Invalid spring tendon gear: " + spring);
}

void read_leg_parameters(const mjModel* m, int base, const char* const (&names)[6],
    const int (&joints)[6], MjcfParameters& out, int (&hips)[2], int (&wheels)[2])
{
    for (int side = 0; side < 2; ++side)
    {
        const std::string prefix = side ? "r" : "l";
        auto& leg = out.controller.leg[side];
        const int hip = find(m, mjOBJ_BODY, "robot/" + prefix + "link1");
        const int knee = find(m, mjOBJ_BODY, "robot/" + prefix + "link1_child1");
        const int wheel = find(m, mjOBJ_BODY, "robot/" + prefix + "wlink");
        const int hip4 = find(m, mjOBJ_BODY, "robot/" + prefix + "link4");
        const int knee4 = find(m, mjOBJ_BODY, "robot/" + prefix + "link4_child1");
        const int link4b = find(m, mjOBJ_BODY, "robot/" + prefix + "link4_child2");
        const int link4c = find(m, mjOBJ_BODY, "robot/" + prefix + "link4_child3");
        check_body(m, hip, base, prefix + "link1");
        check_body(m, knee, hip, prefix + "link1_child1");
        check_body(m, wheel, knee, prefix + "wlink");
        check_body(m, hip4, base, prefix + "link4");
        check_body(m, knee4, hip4, prefix + "link4_child1");
        check_body(m, link4b, knee4, prefix + "link4_child2");
        check_body(m, link4c, link4b, prefix + "link4_child3");
        require(m->jnt_bodyid[joints[side * 3]] == hip &&
                    m->jnt_bodyid[joints[side * 3 + 1]] == hip4 &&
                    m->jnt_bodyid[joints[side * 3 + 2]] == wheel,
            "Named motor joints are attached to unexpected bodies");
        require(std::abs(m->body_pos[3 * hip] - m->body_pos[3 * hip4]) < 1e-6 &&
                    std::abs(m->body_pos[3 * hip + 2] - m->body_pos[3 * hip4 + 2]) < 1e-6,
            "VMC requires both hip joints to share the same X/Z anchor");
        const char* passive_suffix[] = {"link1child1joint", "link4child1joint", "link4child2joint",
            "link4child3joint"};
        const int passive_bodies[] = {knee, knee4, link4b, link4c};
        for (int k = 0; k < 4; ++k)
        {
            const std::string name = "robot/" + prefix + passive_suffix[k];
            const int joint = find(m, mjOBJ_JOINT, name);
            axis_y(m, joint, name);
            require(m->jnt_bodyid[joint] == passive_bodies[k],
                "Passive joint is attached to an unexpected body: " + name);
        }
        hips[side] = hip;
        wheels[side] = wheel;
        const mjtNum *b = m->body_pos + 3 * knee, *c = m->body_pos + 3 * wheel,
                     *d4 = m->body_pos + 3 * knee4;
        const double theta1 = std::atan2(-b[2], b[0]), theta2 = std::atan2(-c[2], c[0]),
                     theta4 = std::atan2(-d4[2], d4[0]);
        leg.link1 = static_cast<float>(std::hypot(b[0], b[2]));
        leg.link2 = static_cast<float>(std::hypot(c[0], c[2]));
        require(leg.link1 > 0 && leg.link2 > 0, "Invalid MJCF leg link lengths");
        const int p = find(m, mjOBJ_SITE, "robot/" + prefix + "springsite1"),
                  q = find(m, mjOBJ_SITE, "robot/" + prefix + "springsite2");
        require(m->site_bodyid[p] == hip && m->site_bodyid[q] == knee,
            "Unsupported spring site placement");
        const mjtNum *p1 = m->site_pos + 3 * p, *p2 = m->site_pos + 3 * q;
        leg.spring_p1_radius = static_cast<float>(std::hypot(p1[0], p1[2]));
        leg.spring_p1_angle = static_cast<float>(std::atan2(-p1[2], p1[0]) - theta1);
        leg.spring_p2_radius = static_cast<float>(std::hypot(p2[0], p2[2]));
        leg.spring_p2_angle = static_cast<float>(std::atan2(-p2[2], p2[0]) - theta2);
        leg.spring_span = static_cast<float>(b[1] + p2[1] - p1[1]);
        for (int k = 0; k < 2; ++k)
        {
            const int i = side * 3 + k, j = joints[i];
            const double joint_axis = axis_y(m, j, names[i]);
            const double logical_sign = (side ? -1.0 : 1.0) * joint_axis;
            out.motor_sign[i] = logical_sign;
            const double initial_angle = (k == 0 ? theta1 - pi : theta4) * (side ? -1.0 : 1.0);
            out.motor_offset[i] = initial_angle - logical_sign * m->qpos0[m->jnt_qposadr[j]];
            leg.hip_lower[k] = static_cast<float>(
                std::min(logical_sign * out.torque_lower[i], logical_sign * out.torque_upper[i]));
            leg.hip_upper[k] = static_cast<float>(
                std::max(logical_sign * out.torque_lower[i], logical_sign * out.torque_upper[i]));
        }
        const int wi = side * 3 + 2;
        out.motor_sign[wi] = (side ? 1.0 : -1.0) * axis_y(m, joints[wi], names[wi]);
        leg.wheel_lower = static_cast<float>(std::min(out.motor_sign[wi] * out.torque_lower[wi],
            out.motor_sign[wi] * out.torque_upper[wi]));
        leg.wheel_upper = static_cast<float>(std::max(out.motor_sign[wi] * out.torque_lower[wi],
            out.motor_sign[wi] * out.torque_upper[wi]));
        leg.wheel_radius = static_cast<float>(wheel_collision_radius(m, wheel, joints[wi]));
        leg.wheel_mass = static_cast<float>(m->body_subtreemass[wheel]);
        validate_spring_tendon(m, side, p, q);
    }
}

void read_keyframe_lengths(const mjModel* m, mjData* d, int base, const int (&hips)[2],
    const int (&wheels)[2], chassis::ModelParameters& cfg)
{
    const char* keys[] = {"robot/compressed_15cm", "robot/home", "robot/extended_35cm"};
    float* lengths[] = {&cfg.min_length, &cfg.home_length, &cfg.max_length};
    for (int i = 0; i < 3; ++i)
    {
        mj_resetDataKeyframe(m, d, find(m, mjOBJ_KEY, keys[i]));
        mj_forward(m, d);
        const double left = leg_length(d, base, hips[0], wheels[0]),
                     right = leg_length(d, base, hips[1], wheels[1]);
        require(std::abs(left - right) < 0.002,
            "MJCF leg keyframe lengths differ by more than 2 mm");
        *lengths[i] = static_cast<float>((left + right) / 2);
    }
    require(cfg.min_length < cfg.home_length && cfg.home_length < cfg.max_length,
        "MJCF leg keyframes are not ordered by length");
}
} // namespace

MjcfParameters read_mjcf_parameters(const mjModel* m, mjData* d)
{
    MjcfParameters out;
    auto& cfg = out.controller;
    require(m->opt.timestep > 0 && std::isfinite(m->opt.timestep), "Invalid MJCF timestep");
    require(std::abs(m->opt.gravity[0]) + std::abs(m->opt.gravity[1]) < 1e-9 &&
                m->opt.gravity[2] < 0,
        "Controller requires MJCF gravity along negative Z");
    cfg.timestep = static_cast<float>(m->opt.timestep);
    cfg.gravity = static_cast<float>(-m->opt.gravity[2]);
    const int base = find(m, mjOBJ_BODY, "robot/base_link");
    const char* names[] = {"ljoint1", "ljoint4", "lwheel", "rjoint1", "rjoint4", "rwheel"};
    int joints[6]{};
    int hips[2]{}, wheels[2]{};
    read_motor_parameters(m, names, out, joints);
    read_leg_parameters(m, base, names, joints, out, hips, wheels);
    cfg.supported_mass =
        static_cast<float>(m->body_subtreemass[base] - m->body_subtreemass[wheels[0]] -
                           m->body_subtreemass[wheels[1]]);
    require(cfg.supported_mass > 0, "Invalid MJCF supported mass");
    read_keyframe_lengths(m, d, base, hips, wheels, cfg);
    return out;
}
