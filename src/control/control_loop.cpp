#include "control/control_loop.hpp"

#include <chrono>

namespace gw::control {

using clock = std::chrono::steady_clock;

ControlLoop::ControlLoop(std::vector<std::unique_ptr<IMotionAxis>> axes,
                         double period_seconds)
    : axes_(std::move(axes)), period_s_(period_seconds) {}

ControlLoop::~ControlLoop() { stop(); }

void ControlLoop::start() {
    if (running_.exchange(true)) return;
    thread_ = std::thread(&ControlLoop::run, this);
}

void ControlLoop::stop() {
    if (!running_.exchange(false)) return;
    if (thread_.joinable()) thread_.join();
}

void ControlLoop::run() {
    const auto period = std::chrono::duration_cast<clock::duration>(
        std::chrono::duration<double>(period_s_));
    auto next = clock::now() + period;

    while (running_.load(std::memory_order_relaxed)) {
        // 1) Drain inbound commands (newest-wins per axis would also be fine).
        while (auto c = cmd_ring_.pop()) {
            if (c->axis < axes_.size()) axes_[c->axis]->setCommand(c->cmd);
        }

        // 2) Cyclic update of every axis. On real hardware this is bracketed
        //    by ec_send_processdata() / ec_receive_processdata().
        for (auto& axis : axes_) axis->update(period_s_);

        // 3) Publish telemetry out to the non-RT side.
        const auto now = clock::now();
        const double jitter_us =
            std::chrono::duration<double, std::micro>(now - next).count();
        for (size_t i = 0; i < axes_.size(); ++i) {
            tlm_ring_.push({i, axes_[i]->telemetry(), jitter_us});
        }

        // 4) Sleep until the next period boundary (absolute, drift-free).
        next += period;
        std::this_thread::sleep_until(next);
    }
}

}  // namespace gw::control
