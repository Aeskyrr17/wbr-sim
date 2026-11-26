#include "control_thread.hpp"

namespace chassis
{
ControlThread::ControlThread(bool start_balanced, const ModelParameters& model)
    : controller_(start_balanced, model), worker_(&ControlThread::Run, this)
{
}

ControlThread::~ControlThread()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    wake_.notify_one();
    worker_.join();
}

Output ControlThread::Update(const Feedback& feedback, const Command& command)
{
    std::unique_lock<std::mutex> lock(mutex_);
    feedback_ = feedback;
    command_ = command;
    error_ = nullptr;
    pending_ = true;
    wake_.notify_one();
    wake_.wait(lock,
        [this]
        {
            return !pending_;
        });
    if (error_)
    {
        std::rethrow_exception(error_);
    }
    return output_;
}

void ControlThread::Run()
{
    std::unique_lock<std::mutex> lock(mutex_);
    while (true)
    {
        wake_.wait(lock,
            [this]
            {
                return pending_ || stopping_;
            });
        if (stopping_)
        {
            return;
        }
        const Feedback feedback = feedback_;
        const Command command = command_;
        lock.unlock();
        Output result{};
        std::exception_ptr error;
        try
        {
            result = controller_.Update(feedback, command);
        }
        catch (...)
        {
            error = std::current_exception();
        }
        lock.lock();
        output_ = result;
        error_ = error;
        pending_ = false;
        wake_.notify_one();
    }
}
} // namespace chassis
