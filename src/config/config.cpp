#include "wbr_control/config.hpp"

#include <yaml-cpp/yaml.h>

namespace wbr_control
{
namespace
{
void pid(const YAML::Node& n, controller::pid_params& p)
{
    if (!n) return;
    p.kp = n["kp"].as<float>(p.kp); p.ki = n["ki"].as<float>(p.ki); p.kd = n["kd"].as<float>(p.kd);
    p.max_out = n["max_out"].as<float>(p.max_out); p.max_i_out = n["max_i"].as<float>(p.max_i_out);
    if (n["mode"]) p.mode = n["mode"].as<std::string>() == "dvel" ? controller::pid_mode::dvel : controller::pid_mode::position;
}
void phi_pid(const YAML::Node& n, controller::phi_state_pid& p)
{
    if (!n) return;
    p.kp = n["kp"].as<float>(p.kp); p.kd = n["kd"].as<float>(p.kd); p.slope = n["slope"].as<float>(p.slope);
}
}

bool load_config(const std::string& path, config& out, std::string& error)
{
    try
    {
        const auto root = YAML::LoadFile(path);
        out = {};
        out.ipc_prefix = root["ipc_prefix"].as<std::string>(out.ipc_prefix);
        if (root["timestep"])
            out.control_hz = 1.0f / root["timestep"].as<float>();
        const auto control = root["control"];
        if (control)
        {
            out.chassis.force_relax = control["force_relax"].as<bool>(false);
            out.chassis.imu_offset_x = control["imu_offset_x"].as<float>(out.chassis.imu_offset_x);
            if (control["command"])
            {
                out.chassis.max_cmd_velocity = control["command"]["max_velocity"].as<float>(out.chassis.max_cmd_velocity);
                out.chassis.max_cmd_yaw_rate = control["command"]["max_yaw_rate"].as<float>(out.chassis.max_cmd_yaw_rate);
            }
            if (control["motor_zero_rad"])
                for (std::size_t i = 0; i < 6 && i < control["motor_zero_rad"].size(); ++i)
                    out.chassis.motor_zero_rad[i] = control["motor_zero_rad"][i].as<float>();
            const auto p = control["pid"];
            if (p)
            {
                pid(p["leg"]["len"], out.chassis.leg_pid.len); pid(p["leg"]["phi"], out.chassis.leg_pid.phi);
                pid(p["roll"], out.chassis.fsm_pid.roll); pid(p["len_balance"], out.chassis.fsm_pid.len_balance);
                phi_pid(p["recover"], out.chassis.fsm_pid.recover); phi_pid(p["flatten"]["high_phi"], out.chassis.fsm_pid.flatten_high);
                phi_pid(p["flatten"]["low_phi"], out.chassis.fsm_pid.flatten_low); phi_pid(p["neutral"], out.chassis.fsm_pid.neutral);
                out.chassis.fsm_pid.recover_kick_torque = p["recover"]["kick_torque"].as<float>(out.chassis.fsm_pid.recover_kick_torque);
            }
            const auto fsm = control["fsm"];
            if (fsm)
            {
                out.chassis.fsm.enter_normal_alpha = fsm["enter_normal_alpha"].as<float>(out.chassis.fsm.enter_normal_alpha);
                out.chassis.fsm.enter_normal_ticks = fsm["enter_normal_ticks"].as<std::uint32_t>(out.chassis.fsm.enter_normal_ticks);
                out.chassis.fsm.exit_relax_alpha = fsm["exit_relax_alpha"].as<float>(out.chassis.fsm.exit_relax_alpha);
                out.chassis.fsm.exit_relax_ticks = fsm["exit_relax_ticks"].as<std::uint32_t>(out.chassis.fsm.exit_relax_ticks);
                out.chassis.fsm.offground_min_air_ticks = fsm["offground_min_air_ticks"].as<std::uint32_t>(out.chassis.fsm.offground_min_air_ticks);
            }
        }
        out.chassis.control_dt = 1.0f / out.control_hz;
        return true;
    }
    catch (const std::exception& ex) { error = ex.what(); return false; }
}
}  // namespace wbr_control
