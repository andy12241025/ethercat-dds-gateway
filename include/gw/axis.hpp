#pragma once

#include <cstdint>
#include <string>

#include "gw/cia402.hpp"

namespace gw {

// Static description of one physical axis. The encoder count differs wildly
// between vendors (Inovance 23-bit = 8,388,608 cnt/rev vs Leadshine 1000-line
// = 4,000 cnt/rev), so everything above the driver is expressed in
// revolutions and the profile carries the scaling needed to talk to raw PDOs.
struct AxisProfile {
    std::string name;            // logical axis id, e.g. "servo_x"
    std::string vendor;          // free text, e.g. "Inovance SV660N-S1R6I"
    uint32_t counts_per_rev = 0; // encoder counts per motor revolution
    double max_velocity_rps = 0; // safety/clamp limit [rev/s]
    double max_accel_rps2 = 0;   // accel limit for profile generation [rev/s^2]
    cia402::OpMode default_mode = cia402::OpMode::CyclicSyncPosition;
    bool supports_torque = false;// CST/PT available (servo yes, stepper no)

    int64_t revToCounts(double rev) const {
        return static_cast<int64_t>(rev * static_cast<double>(counts_per_rev));
    }
    double countsToRev(int64_t counts) const {
        return counts_per_rev ? static_cast<double>(counts) /
                                    static_cast<double>(counts_per_rev)
                              : 0.0;
    }
};

// Command flowing master -> axis (already in normalized engineering units).
struct AxisCommand {
    cia402::OpMode mode = cia402::OpMode::CyclicSyncPosition;
    double target_position_rev = 0.0;
    double target_velocity_rps = 0.0;
    double target_torque = 0.0;  // normalized [-1, 1], CST/PT only
    bool enable = false;         // request Operation Enabled
    bool fault_reset = false;    // rising-edge fault clear
};

// Telemetry flowing axis -> master/DDS (normalized engineering units).
struct AxisTelemetry {
    double position_rev = 0.0;
    double velocity_rps = 0.0;
    double torque = 0.0;          // normalized [-1, 1]
    double following_error_rev = 0.0;
    uint16_t statusword = 0;
    cia402::State state = cia402::State::NotReadyToSwitchOn;
    cia402::OpMode mode = cia402::OpMode::None;
    bool fault = false;
    uint64_t cycle = 0;
};

// Uniform handle over a CiA 402 drive. SimAxis implements it in software;
// a future SoemEtherCatAxis will implement the same interface against real
// hardware via SOEM, so the control loop and DDS layer never change.
class IMotionAxis {
public:
    virtual ~IMotionAxis() = default;

    virtual const AxisProfile& profile() const = 0;

    // Latch the latest command (called from the cyclic loop).
    virtual void setCommand(const AxisCommand& cmd) = 0;

    // Advance one control cycle of dt seconds: a sim integrates its model,
    // a real axis would exchange process data over EtherCAT.
    virtual void update(double dt) = 0;

    // Snapshot of the most recent state.
    virtual AxisTelemetry telemetry() const = 0;

    // Inject a fault (used to demo safe-state / recovery handling).
    virtual void injectFault() = 0;
};

}  // namespace gw
