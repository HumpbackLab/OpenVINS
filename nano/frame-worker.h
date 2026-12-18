// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <condition_variable>
#include <exception>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

namespace tidesense_openvins {

// Single producer. The slot stays occupied until the update and output
// callback finish. The producer can track one more frame, never a third.
template<class Frame>
class FrameWorker {
public:
    explicit FrameWorker(std::function<void(Frame &)> consume) : consume_(std::move(consume)) {}

    ~FrameWorker()
    {
        if (!thread_.joinable()) return;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        changed_.notify_one();
        thread_.join();
    }

    void submit(Frame frame)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        wait_idle(lock);
        if (!thread_.joinable())
            thread_ = std::thread([this] { run(); });
        slot_.emplace(std::move(frame));
        changed_.notify_one();
    }

    void drain()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        wait_idle(lock);
    }

private:
    void wait_idle(std::unique_lock<std::mutex> &lock)
    {
        changed_.wait(lock, [&] { return !slot_; });
        if (error_) std::rethrow_exception(error_);
    }

    void run()
    {
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            changed_.wait(lock, [&] { return stop_ || slot_; });
            if (!slot_) return;
            lock.unlock();
            std::exception_ptr failure;
            try {
                consume_(*slot_);
            } catch (...) {
                failure = std::current_exception();
            }
            lock.lock();
            error_ = failure;
            slot_.reset();
            changed_.notify_one();
            if (error_) return;
        }
    }

    std::function<void(Frame &)> consume_;
    std::optional<Frame> slot_;
    std::exception_ptr error_;
    std::mutex mutex_;
    std::condition_variable changed_;
    std::thread thread_;
    bool stop_ = false;
};

} // namespace tidesense_openvins
