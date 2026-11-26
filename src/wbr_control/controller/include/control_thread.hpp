#pragma once

#include "controller.hpp"
#include <condition_variable>
#include <exception>
#include <mutex>
#include <thread>

namespace chassis
{
// One dedicated worker owns the controller state. Each physics tick waits for
// its matching result, so runs remain deterministic even with a separate thread.
class ControlThread
{
public:
    explicit ControlThread(bool start_balanced, const ModelParameters& model = {});
    ~ControlThread();
    ControlThread(const ControlThread&) = delete;
    ControlThread& operator=(const ControlThread&) = delete;
    Output Update(const Feedback& feedback, const Command& command);

private:
    void Run();
    Controller controller_;
    std::mutex mutex_;
    std::condition_variable wake_;
    Feedback feedback_{};
    Command command_{};
    Output output_{};
    std::exception_ptr error_;
    bool pending_ = false, stopping_ = false;
    std::thread worker_;
};
} // namespace chassis
