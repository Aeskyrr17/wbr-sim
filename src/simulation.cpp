#include "simulation.h"

#include <mujoco/mujoco.h>
#include "control_thread.hpp"
#include "mjcf_parameters.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr const char* kFlat = R"(<mujoco model="flat_acceptance_arena">
  <visual><headlight ambient="0.45 0.45 0.45" diffuse="0.65 0.65 0.65" specular="0.05 0.05 0.05"/></visual>
  <asset><texture name="grid" type="2d" builtin="checker" width="512" height="512"
    rgb1="0.2 0.3 0.4" rgb2="0.1 0.15 0.2" mark="cross" markrgb="0.8 0.8 0.8"/>
    <material name="floor_material" texture="grid" texrepeat="1 1" texuniform="true"/></asset>
  <worldbody><light pos="0 0 4" dir="0 0 -1" directional="true" castshadow="false"/>
    <geom name="flat_ground" type="plane" size="30 30 0.05" friction="0.8 0.01 0.001"
      solref="0.01 1" solimp="0.95 0.99 0.001" contype="1" conaffinity="2" material="floor_material"/>
  </worldbody></mujoco>)";

void report(char* error, int size, const std::string& message)
{
    if (error && size > 0)
    {
        std::snprintf(error, static_cast<size_t>(size), "%s", message.c_str());
    }
}

template <typename Fn> int run_guarded(char* error, int size, Fn&& fn)
{
    try
    {
        fn();
        return 0;
    }
    catch (const std::exception& e)
    {
        report(error, size, e.what());
        return -1;
    }
}

int require_id(const mjModel* model, mjtObj type, const char* name)
{
    const int id = mj_name2id(model, type, name);
    if (id < 0)
    {
        throw std::runtime_error(std::string("Missing model element: ") + name);
    }
    return id;
}

using Spec = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;
using Model = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

struct ContactSummary
{
    int wheel_mask = 0;
    bool nonwheel_contact = false;
};
} // namespace

struct WbrSim
{
    Model model{nullptr, mj_deleteModel};
    Data data{nullptr, mj_deleteData};
    std::array<int, 6> q{}, v{}, motor{};
    std::array<int, 2> gq{}, gv{}, gm{}, wheel_body{};
    int root = -1, root_q = -1, home = -1;
    int imu_accel = -1, imu_gyro = -1, imu_quat = -1;
    bool has_spawn = false;
    std::array<double, 3> spawn{};
    std::unique_ptr<chassis::ControlThread> controller;
    MjcfParameters parameters;
    double yaw_unwrapped = 0, previous_yaw = 0;
    bool spin = false, jump_pending = false, stair_pending = false, fly_pending = false;
    bool jump_cancel_pending = false, jump_preparing = false;
    WbrTelemetry telemetry{};

    WbrSim(const char* robot_path, const char* arena_path, const double* position)
    {
        load_scene(robot_path, arena_path);
        bind_handles();
        parameters = read_mjcf_parameters(model.get(), data.get());
        if (position)
        {
            if (!std::isfinite(position[0]) || !std::isfinite(position[1]) ||
                !std::isfinite(position[2]))
            {
                throw std::runtime_error("Spawn coordinates must be finite");
            }
            has_spawn = true;
            std::copy(position, position + 3, spawn.begin());
        }
        reset(0);
    }

    void reset(double pitch, bool start_balanced = true)
    {
        if (!std::isfinite(pitch) || std::abs(pitch) > 1.0)
        {
            throw std::runtime_error("Initial pitch must be within +/-1 rad");
        }
        mj_resetDataKeyframe(model.get(), data.get(), home);
        if (has_spawn)
        {
            std::copy(spawn.begin(), spawn.end(), data->qpos + root_q);
        }
        data->qpos[root_q + 3] = std::cos(pitch / 2);
        data->qpos[root_q + 4] = 0;
        data->qpos[root_q + 5] = std::sin(pitch / 2);
        data->qpos[root_q + 6] = 0;
        mj_forward(model.get(), data.get());
        controller =
            std::make_unique<chassis::ControlThread>(start_balanced, parameters.controller);
        yaw_unwrapped = previous_yaw = 0;
        spin = jump_pending = stair_pending = fly_pending = false;
        jump_cancel_pending = jump_preparing = false;
        telemetry = {};
    }

    ContactSummary inspect_contacts() const
    {
        ContactSummary summary;
        for (int i = 0; i < data->ncon; ++i)
        {
            const int g1 = data->contact[i].geom[0], g2 = data->contact[i].geom[1];
            if (g1 < 0 || g2 < 0)
            {
                continue;
            }
            const int b1 = model->geom_bodyid[g1], b2 = model->geom_bodyid[g2];
            const bool robot1 = model->body_rootid[b1] == root;
            const bool robot2 = model->body_rootid[b2] == root;
            if (robot1 == robot2)
            {
                continue;
            }
            const int body = robot1 ? b1 : b2;
            if (body == wheel_body[0])
            {
                summary.wheel_mask |= 1;
            }
            else if (body == wheel_body[1])
            {
                summary.wheel_mask |= 2;
            }
            else
            {
                summary.nonwheel_contact = true;
            }
        }
        return summary;
    }

    void validate_inputs(double velocity, double yaw_rate, double requested_length) const
    {
        const double yaw_limit = spin ? chassis::spin_rate_limit : 4.0;
        if (!std::isfinite(velocity) || !std::isfinite(yaw_rate) ||
            !std::isfinite(requested_length) || std::abs(velocity) > 2 ||
            std::abs(yaw_rate) > yaw_limit ||
            requested_length < parameters.controller.min_length - 1e-6 ||
            requested_length > parameters.controller.max_length + 1e-6)
        {
            throw std::runtime_error(
                "Command outside valid range: velocity +/-2 m/s, yaw +/-4 rad/s (+/-10 in spin "
                "mode), leg length outside MJCF keyframes");
        }
    }

    void step(double velocity, double yaw_rate, double requested_length, bool enabled)
    {
        const mjtNum* quat = data->sensordata + imu_quat;
        const double w = quat[0], x = quat[1], y = quat[2], z = quat[3];
        const double roll = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
        const double pitch = std::asin(std::clamp(2 * (w * y - z * x), -1.0, 1.0));
        const double yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
        yaw_unwrapped += std::remainder(yaw - previous_yaw, 2 * kPi);
        previous_yaw = yaw;

        const ContactSummary pre_contacts = inspect_contacts();
        chassis::Feedback feedback;
        for (int i = 0; i < 6; ++i)
        {
            const double sign = parameters.motor_sign[i];
            feedback.motors[i] = {
                static_cast<float>(sign * data->qpos[q[i]] + parameters.motor_offset[i]),
                static_cast<float>(sign * data->qvel[v[i]]),
                static_cast<float>(
                    sign * data->actuator_force[motor[i]] * parameters.torque_per_force[i])};
        }
        std::copy_n(quat, 4, feedback.quaternion);
        std::copy_n(data->sensordata + imu_accel, 3, feedback.accel);
        feedback.roll = static_cast<float>(roll);
        feedback.pitch = static_cast<float>(pitch);
        feedback.yaw = static_cast<float>(yaw_unwrapped);
        feedback.gyro_r = static_cast<float>(data->sensordata[imu_gyro]);
        feedback.gyro_p = static_cast<float>(data->sensordata[imu_gyro + 1]);
        feedback.gyro_y = static_cast<float>(data->sensordata[imu_gyro + 2]);
        feedback.wheel_contact[0] = (pre_contacts.wheel_mask & 1) != 0;
        feedback.wheel_contact[1] = (pre_contacts.wheel_mask & 2) != 0;

        chassis::Command command;
        command.velocity = static_cast<float>(velocity);
        command.yaw_rate = static_cast<float>(yaw_rate);
        command.length = static_cast<float>(requested_length);
        command.move = enabled;
        command.spin = spin;
        command.jump = jump_pending;
        command.cancel_jump = jump_cancel_pending;
        command.stair = stair_pending;
        command.fly = fly_pending;
        jump_pending = jump_cancel_pending = stair_pending = fly_pending = false;

        const chassis::Output output = controller->Update(feedback, command);
        jump_preparing = output.jump_preparing;

        std::fill(data->ctrl, data->ctrl + model->nu, 0);
        double motor_torque[6]{};
        for (int i = 0; i < 6; ++i)
        {
            motor_torque[i] = std::clamp(parameters.motor_sign[i] * output.torque[i],
                parameters.torque_lower[i], parameters.torque_upper[i]);
            data->ctrl[motor[i]] = motor_torque[i] / parameters.torque_per_ctrl[i];
        }
        if (enabled)
        {
            data->ctrl[gm[0]] =
                -3 * (data->qpos[gq[0]] - model->qpos0[gq[0]]) - 0.3 * data->qvel[gv[0]];
            data->ctrl[gm[1]] =
                -20 * (data->qpos[gq[1]] - model->qpos0[gq[1]]) - 0.8 * data->qvel[gv[1]];
        }

        mj_step(model.get(), data.get());
        for (int w_idx = mjWARN_BADQPOS; w_idx <= mjWARN_BADCTRL; ++w_idx)
        {
            if (data->warning[w_idx].number)
            {
                throw std::runtime_error("MuJoCo reported an invalid or unstable state");
            }
        }

        telemetry.steps++;
        telemetry.time = data->time;
        telemetry.x = data->qpos[root_q];
        telemetry.y = data->qpos[root_q + 1];
        telemetry.z = data->qpos[root_q + 2];
        telemetry.roll = roll;
        telemetry.pitch = pitch;
        telemetry.yaw = yaw_unwrapped;
        telemetry.speed = output.velocity;
        telemetry.left_length = output.left_length;
        telemetry.right_length = output.right_length;
        telemetry.left_alpha = output.left_alpha;
        telemetry.right_alpha = output.right_alpha;
        telemetry.state = static_cast<int>(output.state);
        telemetry.left_wheel_torque = enabled ? motor_torque[2] : 0;
        telemetry.right_wheel_torque = enabled ? motor_torque[5] : 0;
        telemetry.max_tilt =
            std::max(telemetry.max_tilt, std::acos(std::clamp(1 - 2 * (x * x + y * y), -1.0, 1.0)));
        if (inspect_contacts().nonwheel_contact)
        {
            telemetry.nonwheel_contact_steps++;
        }
    }

private:
    void load_scene(const char* robot_path, const char* arena_path)
    {
        char error[2048]{};
        Spec robot(mj_parseXML(robot_path, nullptr, error, sizeof(error)), mj_deleteSpec);
        if (!robot)
        {
            throw std::runtime_error(std::string("Robot XML: ") + error);
        }
        Spec arena(arena_path && *arena_path
                       ? mj_parseXML(arena_path, nullptr, error, sizeof(error))
                       : mj_parseXMLString(kFlat, nullptr, error, sizeof(error)),
            mj_deleteSpec);
        if (!arena)
        {
            throw std::runtime_error(std::string("Arena XML: ") + error);
        }
        if (!arena_path || !*arena_path)
        {
            arena->option = robot->option;
        }
        if (arena->njmax == -1)
        {
            arena->njmax = robot->njmax;
        }
        if (arena->nconmax == -1)
        {
            arena->nconmax = robot->nconmax;
        }
        if (arena->nkey == 0)
        {
            arena->nkey = robot->nkey;
        }

        mjsBody* world = mjs_findBody(arena.get(), "world");
        mjsBody* robot_base = mjs_findBody(robot.get(), "base_link");
        if (!world || !robot_base)
        {
            throw std::runtime_error("Cannot find scene world or robot base body");
        }
        mjsFrame* frame = mjs_addFrame(world, nullptr);
        if (!mjs_attach(frame->element, robot_base->element, "robot/", ""))
        {
            throw std::runtime_error(std::string("Attach robot: ") + mjs_getError(arena.get()));
        }
        model.reset(mj_compile(arena.get(), nullptr));
        if (!model)
        {
            throw std::runtime_error(std::string("Compile scene: ") + mjs_getError(arena.get()));
        }
        data.reset(mj_makeData(model.get()));
        if (!data)
        {
            throw std::runtime_error("Cannot allocate MuJoCo data");
        }
    }

    void bind_handles()
    {
        const char* names[] = {"ljoint1", "ljoint4", "lwheel", "rjoint1", "rjoint4", "rwheel"};
        for (int i = 0; i < 6; ++i)
        {
            const std::string name = std::string("robot/") + names[i];
            const int joint = require_id(model.get(), mjOBJ_JOINT, name.c_str());
            q[i] = model->jnt_qposadr[joint];
            v[i] = model->jnt_dofadr[joint];
            motor[i] = require_id(model.get(), mjOBJ_ACTUATOR, (name + "_actuator").c_str());
        }
        const char* gimbals[] = {"robot/yaw_hinge", "robot/pitch_hinge"};
        for (int i = 0; i < 2; ++i)
        {
            const int joint = require_id(model.get(), mjOBJ_JOINT, gimbals[i]);
            gq[i] = model->jnt_qposadr[joint];
            gv[i] = model->jnt_dofadr[joint];
            gm[i] = require_id(model.get(), mjOBJ_ACTUATOR,
                (std::string(gimbals[i]) + "_actuator").c_str());
        }
        wheel_body = {require_id(model.get(), mjOBJ_BODY, "robot/lwlink"),
            require_id(model.get(), mjOBJ_BODY, "robot/rwlink")};
        root = require_id(model.get(), mjOBJ_BODY, "robot/base_link");
        root_q = model->jnt_qposadr[require_id(model.get(), mjOBJ_JOINT, "robot/joint_0")];
        home = require_id(model.get(), mjOBJ_KEY, "robot/home");
        imu_accel = model->sensor_adr[require_id(model.get(), mjOBJ_SENSOR, "robot/imu_accel")];
        imu_gyro = model->sensor_adr[require_id(model.get(), mjOBJ_SENSOR, "robot/imu_gyro")];
        imu_quat = model->sensor_adr[require_id(model.get(), mjOBJ_SENSOR, "robot/imu_quat")];
    }
};

extern "C"
{
    WbrSim* wbr_create(const char* robot, const char* arena, const double* spawn, char* error,
        int size)
    {
        try
        {
            if (!robot)
            {
                throw std::runtime_error("Robot path is required");
            }
            return new WbrSim(robot, arena, spawn);
        }
        catch (const std::exception& e)
        {
            report(error, size, e.what());
            return nullptr;
        }
    }

    void wbr_destroy(WbrSim* sim)
    {
        delete sim;
    }

    int wbr_reset(WbrSim* sim, double pitch, char* error, int size)
    {
        return wbr_reset_mode(sim, pitch, 1, error, size);
    }

    int wbr_reset_mode(WbrSim* sim, double pitch, int start_balanced, char* error, int size)
    {
        return run_guarded(error, size,
            [&]
            {
                if (!sim)
                {
                    throw std::runtime_error("Invalid simulator");
                }
                sim->reset(pitch, start_balanced != 0);
            });
    }

    void wbr_set_modes(WbrSim* sim, int spin, int jump, int stair, int fly)
    {
        if (!sim)
        {
            return;
        }
        sim->spin = (spin != 0);
        sim->jump_pending |= (jump != 0);
        sim->stair_pending |= (stair != 0);
        sim->fly_pending |= (fly != 0);
    }

    void wbr_cancel_jump(WbrSim* sim)
    {
        if (!sim)
        {
            return;
        }
        sim->jump_pending = false;
        sim->jump_cancel_pending = true;
    }

    int wbr_jump_preparing(const WbrSim* sim)
    {
        return sim && !sim->jump_cancel_pending && (sim->jump_pending || sim->jump_preparing);
    }

    int wbr_wheel_contact_mask(const WbrSim* sim)
    {
        return sim ? sim->inspect_contacts().wheel_mask : 0;
    }

    int wbr_step(WbrSim* sim, int steps, double velocity, double yaw, double length, int enabled,
        char* error, int size)
    {
        return run_guarded(error, size,
            [&]
            {
                if (!sim || steps < 1)
                {
                    throw std::runtime_error("Invalid simulator or step count");
                }
                sim->validate_inputs(velocity, yaw, length);
                for (int i = 0; i < steps; ++i)
                {
                    sim->step(velocity, yaw, length, enabled != 0);
                }
            });
    }

    void wbr_telemetry(const WbrSim* sim, WbrTelemetry* out)
    {
        if (sim && out)
        {
            *out = sim->telemetry;
        }
    }

    void wbr_model_info(const WbrSim* sim, WbrModelInfo* out)
    {
        if (!sim || !out)
        {
            return;
        }
        const auto& p = sim->parameters.controller;
        out->timestep = sim->model->opt.timestep;
        out->gravity = p.gravity;
        out->supported_mass = p.supported_mass;
        out->min_length = p.min_length;
        out->home_length = p.home_length;
        out->max_length = p.max_length;
        for (int i = 0; i < 2; ++i)
        {
            out->link1[i] = p.leg[i].link1;
            out->link2[i] = p.leg[i].link2;
            out->wheel_radius[i] = p.leg[i].wheel_radius;
            out->wheel_mass[i] = p.leg[i].wheel_mass;
        }
        std::copy(sim->parameters.torque_lower.begin(), sim->parameters.torque_lower.end(),
            out->motor_lower);
        std::copy(sim->parameters.torque_upper.begin(), sim->parameters.torque_upper.end(),
            out->motor_upper);
        out->solver_tolerance = sim->model->opt.tolerance;
        out->integrator = sim->model->opt.integrator;
        out->solver = sim->model->opt.solver;
        out->iterations = sim->model->opt.iterations;
        out->spin_rate_default = chassis::spin_rate_default;
        out->spin_rate_limit = chassis::spin_rate_limit;
    }

    int wbr_nq(const WbrSim* sim)
    {
        return sim ? static_cast<int>(sim->model->nq) : 0;
    }

    int wbr_nv(const WbrSim* sim)
    {
        return sim ? static_cast<int>(sim->model->nv) : 0;
    }

    void wbr_copy_state(const WbrSim* sim, double* qpos, double* qvel)
    {
        if (sim && qpos && qvel)
        {
            std::copy_n(sim->data->qpos, sim->model->nq, qpos);
            std::copy_n(sim->data->qvel, sim->model->nv, qvel);
        }
    }

    void wbr_copy_poses(const WbrSim* sim, double* qpos, double* qvel, double* xpos, double* xmat)
    {
        if (!sim)
        {
            return;
        }
        if (qpos)
        {
            std::copy_n(sim->data->qpos, sim->model->nq, qpos);
        }
        if (qvel)
        {
            std::copy_n(sim->data->qvel, sim->model->nv, qvel);
        }
        if (xpos)
        {
            std::copy_n(sim->data->xpos, static_cast<std::size_t>(sim->model->nbody) * 3, xpos);
        }
        if (xmat)
        {
            std::copy_n(sim->data->xmat, static_cast<std::size_t>(sim->model->nbody) * 9, xmat);
        }
    }

    void wbr_save_model(const WbrSim* sim, const char* path)
    {
        if (sim && path)
        {
            mj_saveModel(sim->model.get(), path, nullptr, 0);
        }
    }
}
