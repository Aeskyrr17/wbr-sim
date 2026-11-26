#pragma once

#include <array>
#include <mujoco/mujoco.h>
#include "config_chassis.hpp"

struct MjcfParameters
{
    chassis::ModelParameters controller;
    std::array<double, 6> motor_sign{}, motor_offset{}, torque_lower{}, torque_upper{},
        torque_per_ctrl{}, torque_per_force{};
};

// Extract the robot's physical parameters and encoder mapping from the compiled scene.
MjcfParameters read_mjcf_parameters(const mjModel* model, mjData* data);
