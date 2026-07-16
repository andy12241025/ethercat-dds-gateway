#pragma once

#include "gw/axis.hpp"

namespace gw::sim {

// Software model of a CiA 402 drive. It walks the standard state machine in
// response to the enable/fault-reset flags and integrates a rate/accel
// limited motion model. Position is quantized to the profile's encoder
// resolution, so a 4000 cnt/rev stepper visibly steps while an 8.3M cnt/rev
// servo looks continuous - exactly the behaviour you see on real hardware.
class SimAxis final : public IMotionAxis {
public:
    explicit SimAxis(AxisProfile profile);

    const AxisProfile& profile() const override { return profile_; }
    void setCommand(const AxisCommand& cmd) override { cmd_ = cmd; }
    void update(double dt) override;
    AxisTelemetry telemetry() const override { return tlm_; }
    void injectFault() override { fault_ = true; }

private:
    void advanceStateMachine();
    void integrateMotion(double dt);

    AxisProfile profile_;
    AxisCommand cmd_{};
    AxisTelemetry tlm_{};

    cia402::State state_ = cia402::State::SwitchOnDisabled;
    double position_rev_ = 0.0;
    double velocity_rps_ = 0.0;
    double commanded_pos_rev_ = 0.0;  // internal CSP setpoint after limiting
    bool fault_ = false;
    bool prev_fault_reset_ = false;
    uint64_t cycle_ = 0;
};

}  // namespace gw::sim
