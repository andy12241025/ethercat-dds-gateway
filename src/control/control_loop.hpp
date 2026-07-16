#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "gw/axis.hpp"
#include "gw/spsc_ring.hpp"

namespace gw::control {

// A command addressed to a specific axis index, as it crosses the lock-free
// boundary from the non-RT side into the cyclic loop.
struct AddressedCommand {
    size_t axis = 0;
    AxisCommand cmd{};
};

// Telemetry for one axis tagged with its index and a loop timestamp.
struct AddressedTelemetry {
    size_t axis = 0;
    AxisTelemetry tlm{};
    double loop_jitter_us = 0.0;  // measured cycle-time error
};

// Drives a set of axes at a fixed period on its own thread. This stands in
// for the hard-real-time EtherCAT cyclic task; on real hardware the same loop
// runs SCHED_FIFO on an isolated core and calls SOEM send/receive each cycle.
class ControlLoop {
public:
    static constexpr size_t kCmdCapacity = 256;
    static constexpr size_t kTlmCapacity = 4096;

    ControlLoop(std::vector<std::unique_ptr<IMotionAxis>> axes,
                double period_seconds);
    ~ControlLoop();

    void start();
    void stop();

    // Non-RT producers/consumers.
    bool postCommand(size_t axis, const AxisCommand& cmd) {
        return cmd_ring_.push({axis, cmd});
    }
    std::optional<AddressedTelemetry> pollTelemetry() {
        return tlm_ring_.pop();
    }

    size_t axisCount() const { return axes_.size(); }
    const AxisProfile& profile(size_t i) const { return axes_[i]->profile(); }

private:
    void run();

    std::vector<std::unique_ptr<IMotionAxis>> axes_;
    double period_s_;
    std::atomic<bool> running_{false};
    std::thread thread_;

    SpscRing<AddressedCommand, kCmdCapacity> cmd_ring_;
    SpscRing<AddressedTelemetry, kTlmCapacity> tlm_ring_;
};

}  // namespace gw::control
