#pragma once

#include <array>
#include <cstddef>

namespace x3::prediction {

inline constexpr std::size_t kHorizon = 12;

struct State {
    double x;      // m
    double y;      // m
    double speed;  // m/s, signed forward speed
    double yaw;    // rad, unwrapped during prediction
};

struct Control {
    double speed_command;  // m/s
    double yaw_rate;       // rad/s
};

using ControlSequence = std::array<Control, kHorizon>;
using Trajectory = std::array<State, kHorizon + 1>;

State step(const State& state, const Control& control) noexcept;
Trajectory rollout(const State& initial, const ControlSequence& controls) noexcept;

}  // namespace x3::prediction
