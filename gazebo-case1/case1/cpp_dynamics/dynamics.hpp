#pragma once

#include <vector>

namespace case1 {

// SI units: position in m, speed in m/s, yaw in rad.
struct State {
    double x;
    double y;
    double speed;
    double yaw;
};

struct Control {
    double acceleration;  // m/s²
    double yaw_rate;      // rad/s
};

State step(const State& state, const Control& control);

// The first sample is the initial state, followed by one sample per control.
std::vector<State> rollout(State initial, const std::vector<Control>& controls);

}  // namespace case1
