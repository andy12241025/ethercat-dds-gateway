#include "sim/sim_axis.hpp"

#include <algorithm>
#include <cmath>

namespace gw::sim {

namespace {
double clampAbs(double v, double limit) {
    if (limit <= 0.0) return v;
    return std::clamp(v, -limit, limit);
}
}  // namespace

SimAxis::SimAxis(AxisProfile profile) : profile_(std::move(profile)) {
    tlm_.mode = profile_.default_mode;
    cmd_.mode = profile_.default_mode;
}

void SimAxis::advanceStateMachine() {
    // Rising-edge fault reset.
    if (cmd_.fault_reset && !prev_fault_reset_) {
        fault_ = false;
    }
    prev_fault_reset_ = cmd_.fault_reset;

    if (fault_) {
        state_ = cia402::State::Fault;
        return;
    }

    if (!cmd_.enable) {
        // Drop back toward a safe, de-energized state.
        state_ = cia402::State::SwitchOnDisabled;
        return;
    }

    // Walk one transition per cycle toward Operation Enabled, mimicking the
    // handshake a real drive performs over a few cycles.
    switch (state_) {
        case cia402::State::SwitchOnDisabled:
            state_ = cia402::State::ReadyToSwitchOn;
            break;
        case cia402::State::ReadyToSwitchOn:
            state_ = cia402::State::SwitchedOn;
            break;
        case cia402::State::SwitchedOn:
            state_ = cia402::State::OperationEnabled;
            break;
        case cia402::State::OperationEnabled:
            break;
        default:
            state_ = cia402::State::SwitchOnDisabled;
            break;
    }
}

void SimAxis::integrateMotion(double dt) {
    if (state_ != cia402::State::OperationEnabled) {
        // Decelerate to rest when not enabled.
        velocity_rps_ = 0.0;
        return;
    }

    const double vmax = profile_.max_velocity_rps;
    const double amax = profile_.max_accel_rps2 > 0 ? profile_.max_accel_rps2
                                                    : 1e9;

    double target_vel = 0.0;
    switch (cmd_.mode) {
        case cia402::OpMode::CyclicSyncPosition:
        case cia402::OpMode::ProfilePosition: {
            // Trapezoidal approach: pick a velocity that can still stop in
            // time given the remaining distance, sign toward the target.
            const double err = cmd_.target_position_rev - position_rev_;
            const double one_count =
                profile_.counts_per_rev ? 1.0 / profile_.counts_per_rev : 1e-12;
            // Settle cleanly once inside one encoder count to avoid dithering.
            if (std::fabs(err) <= one_count &&
                std::fabs(velocity_rps_) <= amax * dt) {
                position_rev_ = cmd_.target_position_rev;
                velocity_rps_ = 0.0;
                commanded_pos_rev_ = cmd_.target_position_rev;
                return;
            }
            const double stop_v = std::sqrt(2.0 * amax * std::fabs(err));
            target_vel = std::copysign(std::min(stop_v, vmax), err);
            break;
        }
        case cia402::OpMode::CyclicSyncVelocity:
        case cia402::OpMode::ProfileVelocity:
            target_vel = clampAbs(cmd_.target_velocity_rps, vmax);
            break;
        case cia402::OpMode::CyclicSyncTorque:
        case cia402::OpMode::ProfileTorque:
            // Crude torque->accel model for demo purposes.
            target_vel = clampAbs(velocity_rps_ + cmd_.target_torque * amax * dt,
                                   vmax);
            break;
        default:
            target_vel = 0.0;
            break;
    }

    // Accel-limit the velocity change.
    const double dv = std::clamp(target_vel - velocity_rps_, -amax * dt, amax * dt);
    velocity_rps_ += dv;
    position_rev_ += velocity_rps_ * dt;
    commanded_pos_rev_ = cmd_.target_position_rev;
}

void SimAxis::update(double dt) {
    advanceStateMachine();
    integrateMotion(dt);

    // Quantize reported position to the encoder grid of this specific drive.
    const double quantized =
        profile_.counts_per_rev
            ? profile_.countsToRev(profile_.revToCounts(position_rev_))
            : position_rev_;

    tlm_.position_rev = quantized;
    tlm_.velocity_rps = velocity_rps_;
    // Fake torque: proportional to acceleration demand, normalized.
    tlm_.torque = profile_.max_accel_rps2 > 0
                      ? clampAbs(velocity_rps_ / std::max(profile_.max_velocity_rps,
                                                          1e-6),
                                 1.0)
                      : 0.0;
    tlm_.following_error_rev =
        (cmd_.mode == cia402::OpMode::CyclicSyncPosition)
            ? commanded_pos_rev_ - quantized
            : 0.0;
    tlm_.state = state_;
    tlm_.statusword = cia402::statuswordFromState(state_);
    tlm_.mode = cmd_.mode;
    tlm_.fault = fault_;
    tlm_.cycle = cycle_++;
}

}  // namespace gw::sim
