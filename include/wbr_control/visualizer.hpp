#pragma once

#include "wbr_control/control_loop.hpp"

#include <atomic>
#include <mutex>
#include <string>
#include <thread>

namespace wbr_control
{

class visualizer
{
public:
    ~visualizer();

    bool start(int first_port = 2000, int last_port = 2010);
    void publish(const telemetry& sample);
    void stop();

    int port() const;

private:
    void serve();

    std::atomic<bool> running_{false};
    std::thread thread_;
    mutable std::mutex mutex_;
    std::string latest_event_;
    bool event_pending_ = false;
    int server_fd_ = -1;
    int port_ = 0;
    int first_port_ = 2000;
    int last_port_ = 2010;
};

}  // namespace wbr_control
