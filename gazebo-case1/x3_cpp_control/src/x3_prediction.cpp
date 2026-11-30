#include "x3_prediction.hpp"

#include <cmath>

namespace x3::prediction {
namespace {

// Match the low-speed X3 model in x3_dmpc.py.
constexpr double kTimeStep = 0.10;
constexpr double kVelocityTimeConstant = 0.62;
const double kDecay = std::exp(-kTimeStep / kVelocityTimeConstant);
const double kIntegratedDecay = kVelocityTimeConstant * (1.0 - kDecay);

}  // namespace

State step(const State& state, const Control& control) noexcept {
    const double next_speed = kDecay * state.speed + (1.0 - kDecay) * control.speed_command;
    const double distance = control.speed_command * kTimeStep
        + (state.speed - control.speed_command) * kIntegratedDecay;
    return {
        state.x + distance * std::cos(state.yaw),
        state.y + distance * std::sin(state.yaw),
        next_speed,
        state.yaw + kTimeStep * control.yaw_rate,
    };
}

Trajectory rollout(const State& initial, const ControlSequence& controls) noexcept {
    Trajectory states{};
    states[0] = initial;
    for (std::size_t index = 0; index < controls.size(); ++index) {
        states[index + 1] = step(states[index], controls[index]);
    }
    return states;
}

}  // namespace x3::prediction
