#include "wbr_control/transport.hpp"

#include <cstdio>

namespace wbr_control
{

bool transport::start(const std::string& topic_namespace)
{
    std::string error;
    if (!client_.start(topic_namespace, "wbr_control", error))
    {
        std::fprintf(stderr, "wbr_control: transport start failed: %s\n", error.c_str());
        return false;
    }
    client_.set_register_ack_handler([this](const robot_sdk::register_ack_message& ack) {
        if (!ack.accepted) return;
        std::lock_guard<std::mutex> lock(mutex_);
        reset_epoch_ = epoch_ != 0 && epoch_ != ack.sync.epoch;
        epoch_ = ack.sync.epoch;
        registered_ = true;
    });
    client_.set_state_handler([this](const robot_sdk::state_envelope& envelope) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = envelope.body;
        have_state_ = true;
    });
    client_.set_input_handler([this](const robot_sdk::input_message& input) {
        std::lock_guard<std::mutex> lock(mutex_);
        keyboard_ = input.keyboard;
    });
    client_.set_tick_handler([this](const robot_sdk::tick_message& tick) {
        std::lock_guard<std::mutex> lock(mutex_);
        tick_ = tick;
        have_tick_ = true;
        tick_cv_.notify_one();
    });
    register_client();
    return true;
}

bool transport::wait(robot_sdk::low_state& state, robot_sdk::keyboard_state& keyboard,
                     robot_sdk::tick_message& tick, bool& reset)
{
    std::unique_lock<std::mutex> lock(mutex_);
    tick_cv_.wait_for(lock, std::chrono::milliseconds(20), [this] { return have_tick_; });
    if (!have_tick_ || !have_state_ || !registered_)
    {
        lock.unlock();
        register_client();
        return false;
    }
    state = state_;
    keyboard = keyboard_;
    tick = tick_;
    reset = reset_epoch_;
    reset_epoch_ = false;
    have_tick_ = false;
    return true;
}

void transport::send(const robot_sdk::tick_message& tick, const robot_sdk::low_command& command)
{
    robot_sdk::command_envelope envelope{};
    envelope.sync = tick.sync;
    envelope.sync.session_id = 100;
    envelope.sync.client_id = 1;
    envelope.body = command;
    client_.send_commit(envelope);
}

void transport::register_client()
{
    robot_sdk::register_message request{};
    request.client_id = 1;
    request.session_id = 100;
    request.motor_begin = 0;
    request.motor_count = 6;
    std::string error;
    client_.register_client(request, error);
}

void transport::stop() { client_.stop(); }

}  // namespace wbr_control
