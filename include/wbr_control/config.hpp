#pragma once

#include "wbr_control/controller/config.hpp"

#include <string>

namespace wbr_control
{

struct config
{
    std::string ipc_prefix = "wbr";
    float control_hz = 1000.0f;
    controller::chassis_config chassis{};
};

bool load_config(const std::string& path, config& out, std::string& error);

}  // namespace wbr_control
