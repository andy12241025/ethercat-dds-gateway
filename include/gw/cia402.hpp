#pragma once

#include <cstdint>
#include <string_view>

// Minimal, vendor-agnostic CiA 402 (CANopen over EtherCAT drive profile)
// helpers. Both the Inovance SV660N servo and the Leadshine CL3C-EC507
// stepper expose this exact profile, so the gateway logic stays identical
// across vendors and only the per-axis byte layout (PDO mapping) differs.
namespace gw::cia402 {

// 0x6060 Modes of operation (values defined by CiA 402 / IEC 61800-7).
enum class OpMode : int8_t {
    None = 0,
    ProfilePosition = 1,        // PP
    ProfileVelocity = 3,        // PV
    ProfileTorque = 4,          // PT
    Homing = 6,                 // HM
    CyclicSyncPosition = 8,     // CSP
    CyclicSyncVelocity = 9,     // CSV
    CyclicSyncTorque = 10,      // CST
};

// Drive state machine (CiA 402 / DS402).
enum class State : uint8_t {
    NotReadyToSwitchOn,
    SwitchOnDisabled,
    ReadyToSwitchOn,
    SwitchedOn,
    OperationEnabled,
    QuickStopActive,
    FaultReactionActive,
    Fault,
};

// Controlword (0x6040) command bit-patterns to request transitions.
namespace controlword {
inline constexpr uint16_t kShutdown = 0x0006;        // -> Ready to switch on
inline constexpr uint16_t kSwitchOn = 0x0007;        // -> Switched on
inline constexpr uint16_t kEnableOperation = 0x000F; // -> Operation enabled
inline constexpr uint16_t kDisableVoltage = 0x0000;  // -> Switch on disabled
inline constexpr uint16_t kQuickStop = 0x0002;       // -> Quick stop active
inline constexpr uint16_t kFaultReset = 0x0080;      // rising edge clears fault
}  // namespace controlword

// Decode the drive State from a statusword (0x6041) per the standard masks.
inline State stateFromStatusword(uint16_t sw) {
    // Bits checked: 0..3, 5, 6 (see CiA 402 state table).
    if ((sw & 0x004F) == 0x0000) return State::NotReadyToSwitchOn;
    if ((sw & 0x004F) == 0x0040) return State::SwitchOnDisabled;
    if ((sw & 0x006F) == 0x0021) return State::ReadyToSwitchOn;
    if ((sw & 0x006F) == 0x0023) return State::SwitchedOn;
    if ((sw & 0x006F) == 0x0027) return State::OperationEnabled;
    if ((sw & 0x006F) == 0x0007) return State::QuickStopActive;
    if ((sw & 0x004F) == 0x000F) return State::FaultReactionActive;
    if ((sw & 0x004F) == 0x0008) return State::Fault;
    return State::NotReadyToSwitchOn;
}

// Build a statusword that decodes back to the given state. Used by the
// simulated axis so the same decoding path is exercised end to end.
inline uint16_t statuswordFromState(State s) {
    switch (s) {
        case State::NotReadyToSwitchOn: return 0x0000;
        case State::SwitchOnDisabled:   return 0x0040;
        case State::ReadyToSwitchOn:    return 0x0021;
        case State::SwitchedOn:         return 0x0023;
        case State::OperationEnabled:   return 0x0027;
        case State::QuickStopActive:    return 0x0007;
        case State::FaultReactionActive:return 0x000F;
        case State::Fault:              return 0x0008;
    }
    return 0x0000;
}

// One step of the standard "bring the drive up" sequence: returns the
// controlword to write given where the drive is now. Driving repeatedly
// walks SwitchOnDisabled -> ReadyToSwitchOn -> SwitchedOn -> OperationEnabled.
inline uint16_t controlwordToEnable(State current) {
    switch (current) {
        case State::Fault:
        case State::FaultReactionActive: return controlword::kFaultReset;
        case State::SwitchOnDisabled:    return controlword::kShutdown;
        case State::ReadyToSwitchOn:     return controlword::kSwitchOn;
        case State::SwitchedOn:          return controlword::kEnableOperation;
        case State::OperationEnabled:    return controlword::kEnableOperation;
        default:                         return controlword::kShutdown;
    }
}

inline std::string_view toString(State s) {
    switch (s) {
        case State::NotReadyToSwitchOn: return "NotReadyToSwitchOn";
        case State::SwitchOnDisabled:   return "SwitchOnDisabled";
        case State::ReadyToSwitchOn:    return "ReadyToSwitchOn";
        case State::SwitchedOn:         return "SwitchedOn";
        case State::OperationEnabled:   return "OperationEnabled";
        case State::QuickStopActive:    return "QuickStopActive";
        case State::FaultReactionActive:return "FaultReactionActive";
        case State::Fault:              return "Fault";
    }
    return "?";
}

inline std::string_view toString(OpMode m) {
    switch (m) {
        case OpMode::None:               return "None";
        case OpMode::ProfilePosition:    return "PP";
        case OpMode::ProfileVelocity:    return "PV";
        case OpMode::ProfileTorque:      return "PT";
        case OpMode::Homing:             return "HM";
        case OpMode::CyclicSyncPosition: return "CSP";
        case OpMode::CyclicSyncVelocity: return "CSV";
        case OpMode::CyclicSyncTorque:   return "CST";
    }
    return "?";
}

}  // namespace gw::cia402
