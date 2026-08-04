#pragma once

#include "config.hpp"
#include "controller/balance.hpp"
#include "controller/chassis_fsm.hpp"
#include "controller/imu_fusion.hpp"
#include "controller/leg.hpp"

#include <robot_sdk/types.hpp>

namespace wbr_control
{

robot_sdk::low_command run_controller(
    const robot_sdk::low_state& state,
    const robot_sdk::keyboard_state& keyboard,
    const config& cfg,
    controller::mahony_filter& mahony,
    controller::command_fusion& fusion,
    controller::msg_pendulum_t& pendulum,
    controller::leg_controller& left,
    controller::leg_controller& right,
    controller::odometry& odometry,
    controller::chassis_fsm& fsm);

}  // namespace wbr_control
