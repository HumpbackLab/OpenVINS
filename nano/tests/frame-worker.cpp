// SPDX-License-Identifier: GPL-3.0-or-later
#include "../frame-worker.h"
#include <cassert>
#include <future>
#include <memory>
#include <stdexcept>
#include <vector>

using tidesense_openvins::FrameWorker;

int main()
{
    using Packet = std::unique_ptr<int>;
    std::vector<int> completed;
    std::promise<void> started, release;
    auto resume = release.get_future();
    const auto producer = std::this_thread::get_id();
    {
        FrameWorker<Packet> worker([&](Packet &packet) {
            assert(std::this_thread::get_id() != producer);
            if (!*packet) {
                started.set_value();
                resume.wait();
            }
            completed.push_back(*packet);
        });
        worker.drain();
        worker.submit(std::make_unique<int>(0));
        started.get_future().wait();
        // We can build the next packet while frame zero is still running.
        auto next = std::make_unique<int>(1);
        release.set_value();
        worker.submit(std::move(next));
        // The previous callback must finish before a second submit returns.
        for (int i = 2; i < 2000; ++i)
            worker.submit(std::make_unique<int>(i));
        worker.drain();
        assert(completed.size() == 2000);
        worker.submit(std::make_unique<int>(2000));
    }
    assert(completed.size() == 2001);
    for (int i = 0; i <= 2000; ++i) assert(completed[i] == i);

    FrameWorker<int> failed([](int &) { throw std::runtime_error("correction failed"); });
    failed.submit(1);
    for (int i = 0; i < 2; ++i) {
        bool caught = false;
        try {
            if (i == 0) failed.drain();
            else failed.submit(2);
        } catch (const std::runtime_error &) {
            caught = true;
        }
        assert(caught);
    }
}
