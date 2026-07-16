// Minimal assert-based tests (no external test framework, so the project
// builds and `ctest` passes with zero extra dependencies).

#include <cmath>
#include <cstdio>
#include <memory>

#include "gw/cia402.hpp"
#include "gw/spsc_ring.hpp"
#include "sim/sim_axis.hpp"

using namespace gw;

namespace {
int g_failures = 0;

void check(bool cond, const char* what) {
    if (!cond) {
        std::printf("  FAIL: %s\n", what);
        ++g_failures;
    } else {
        std::printf("  ok:   %s\n", what);
    }
}

void testStatuswordRoundTrip() {
    using cia402::State;
    const State states[] = {State::SwitchOnDisabled, State::ReadyToSwitchOn,
                            State::SwitchedOn, State::OperationEnabled,
                            State::Fault};
    for (State s : states) {
        const uint16_t sw = cia402::statuswordFromState(s);
        check(cia402::stateFromStatusword(sw) == s,
              "statusword decodes back to the same state");
    }
}

void testSpscRing() {
    SpscRing<int, 4> ring;
    check(ring.push(1) && ring.push(2) && ring.push(3),
          "ring accepts up to capacity-1 items");
    check(!ring.push(4), "ring reports full at capacity-1");
    check(ring.pop().value_or(-1) == 1, "ring pops in FIFO order");
    check(ring.popLatest().value_or(-1) == 3, "popLatest drains to newest");
    check(!ring.pop().has_value(), "ring is empty after draining");
}

void testSimAxisReachesTarget() {
    AxisProfile p{.name = "t",
                  .vendor = "test",
                  .counts_per_rev = 4000,
                  .max_velocity_rps = 10.0,
                  .max_accel_rps2 = 100.0,
                  .default_mode = cia402::OpMode::CyclicSyncPosition,
                  .supports_torque = false};
    sim::SimAxis axis(p);

    AxisCommand c;
    c.enable = true;
    c.mode = cia402::OpMode::CyclicSyncPosition;
    c.target_position_rev = 2.0;
    axis.setCommand(c);

    const double dt = 1.0 / 1000.0;
    for (int i = 0; i < 5000; ++i) axis.update(dt);

    const auto t = axis.telemetry();
    check(t.state == cia402::State::OperationEnabled,
          "axis reaches Operation Enabled when enabled");
    check(std::fabs(t.position_rev - 2.0) < 1e-3,
          "CSP axis converges to target position");

    // Fault path.
    axis.injectFault();
    axis.update(dt);
    check(axis.telemetry().state == cia402::State::Fault,
          "injected fault forces Fault state");
}

}  // namespace

int main() {
    std::printf("test_cia402:\n");
    testStatuswordRoundTrip();
    testSpscRing();
    testSimAxisReachesTarget();
    if (g_failures) {
        std::printf("\n%d check(s) FAILED\n", g_failures);
        return 1;
    }
    std::printf("\nall checks passed\n");
    return 0;
}
