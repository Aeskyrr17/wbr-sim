#pragma once

#include <robot_sdk/ecal_client.hpp>

#include <condition_variable>
#include <cstdint>
#include <mutex>

namespace wbr_control
{

class transport
{
public:
    bool start(const std::string& topic_namespace);
    bool wait(robot_sdk::low_state& state, robot_sdk::keyboard_state& keyboard,
              robot_sdk::tick_message& tick, bool& reset);
    void send(const robot_sdk::tick_message& tick, const robot_sdk::low_command& command);
    void stop();

private:
    void register_client();

    robot_sdk::ecal_client client_;
    std::mutex mutex_;
    std::condition_variable tick_cv_;
    robot_sdk::low_state state_{};
    robot_sdk::keyboard_state keyboard_{};
    robot_sdk::tick_message tick_{};
    bool have_state_ = false;
    bool have_tick_ = false;
    bool registered_ = false;
    bool reset_epoch_ = false;
    std::uint32_t epoch_ = 0;
};

}  // namespace wbr_control
