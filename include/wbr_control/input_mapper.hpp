#pragma once

#include "wbr_control/controller/msgs.hpp"
#include <robot_sdk/types.hpp>

namespace wbr_control
{

// WBR-specific interpretation is deliberately outside robot_sdk.
controller::input_snapshot_t map_keyboard(const robot_sdk::keyboard_state& keyboard);

}  // namespace wbr_control
