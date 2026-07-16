// EtherCAT -> DDS motion gateway: M0 console demo.
//
// Spins up the (simulated) two-axis machine that mirrors the real hardware:
//   axis 0: Inovance SV660N-S1R6I AC servo   (23-bit encoder)
//   axis 1: Leadshine CL3C-EC507 stepper     (1000-line / 4000 cnt-rev)
// runs them through a CSP move + velocity hold on a 1 kHz loop, and prints
// the telemetry that will later be published over DDS.

#include <chrono>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "control/control_loop.hpp"
#include "sim/sim_axis.hpp"

using namespace gw;

namespace {

AxisProfile servoProfile() {
    return AxisProfile{
        .name = "servo_x",
        .vendor = "Inovance SV660N-S1R6I",
        .counts_per_rev = 8388608,  // 23-bit single-turn encoder
        .max_velocity_rps = 50.0,   // 3000 rpm
        .max_accel_rps2 = 300.0,
        .default_mode = cia402::OpMode::CyclicSyncPosition,
        .supports_torque = true,
    };
}

AxisProfile stepperProfile() {
    return AxisProfile{
        .name = "stepper_y",
        .vendor = "Leadshine CL3C-EC507 + 57CM23-Z",
        .counts_per_rev = 4000,  // 1000-line incremental x4
        .max_velocity_rps = 15.0,
        .max_accel_rps2 = 80.0,
        .default_mode = cia402::OpMode::CyclicSyncPosition,
        .supports_torque = false,
    };
}

void printRow(const control::AddressedTelemetry& t, const AxisProfile& p) {
    std::printf(
        "  [%-10s] %-3s %-16s pos=%9.4f rev  vel=%8.4f rps  "
        "ferr=%+.2e rev  jit=%+6.1f us\n",
        p.name.c_str(), std::string(cia402::toString(t.tlm.mode)).c_str(),
        std::string(cia402::toString(t.tlm.state)).c_str(), t.tlm.position_rev,
        t.tlm.velocity_rps, t.tlm.following_error_rev, t.loop_jitter_us);
}

}  // namespace

int main() {
    std::vector<std::unique_ptr<IMotionAxis>> axes;
    axes.push_back(std::make_unique<sim::SimAxis>(servoProfile()));
    axes.push_back(std::make_unique<sim::SimAxis>(stepperProfile()));

    const double period = 1.0 / 1000.0;  // 1 kHz cyclic loop
    control::ControlLoop loop(std::move(axes), period);

    std::printf("EtherCAT->DDS gateway (M0 sim) | %zu axes @ %.0f Hz\n",
                loop.axisCount(), 1.0 / period);
    for (size_t i = 0; i < loop.axisCount(); ++i) {
        const auto& p = loop.profile(i);
        std::printf("  axis %zu: %-30s %u cnt/rev\n", i, p.vendor.c_str(),
                    p.counts_per_rev);
    }
    std::printf("\n");

    loop.start();

    auto enableAndMove = [&](size_t axis, double pos_rev) {
        AxisCommand c;
        c.enable = true;
        c.mode = cia402::OpMode::CyclicSyncPosition;
        c.target_position_rev = pos_rev;
        loop.postCommand(axis, c);
    };

    // Phase 1: enable both and command a CSP move.
    enableAndMove(0, 10.0);  // servo: 10 revolutions
    enableAndMove(1, 4.0);   // stepper: 4 revolutions

    const auto t0 = std::chrono::steady_clock::now();
    int phase = 1;
    while (true) {
        const double elapsed =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
                .count();

        if (phase == 1 && elapsed > 1.5) {
            // Phase 2: switch the servo to a constant velocity hold.
            AxisCommand c;
            c.enable = true;
            c.mode = cia402::OpMode::CyclicSyncVelocity;
            c.target_velocity_rps = 5.0;
            loop.postCommand(0, c);
            phase = 2;
        }
        if (elapsed > 3.0) break;

        // Drain the whole stream once, keeping the newest sample per axis.
        std::printf("t=%.2fs\n", elapsed);
        std::vector<std::optional<control::AddressedTelemetry>> latest(
            loop.axisCount());
        while (auto s = loop.pollTelemetry()) {
            if (s->axis < latest.size()) latest[s->axis] = s;
        }
        for (size_t i = 0; i < loop.axisCount(); ++i) {
            if (latest[i]) printRow(*latest[i], loop.profile(i));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
    }

    loop.stop();
    std::printf("\nstopped cleanly.\n");
    return 0;
}
