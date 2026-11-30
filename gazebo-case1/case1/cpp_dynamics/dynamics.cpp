#include "dynamics.hpp"

#include <algorithm>
#include <cmath>

namespace case1 {
namespace {

constexpr double kTimeStep = 0.3;
constexpr double kMinSpeed = 10.0;
constexpr double kMaxSpeed = 150.0;
constexpr double kPi = 3.14159265358979323846;

double wrap_angle(double yaw) {
    const double period = 2.0 * kPi;
    double shifted = std::fmod(yaw + kPi, period);
    // Python's % uses a nonnegative remainder for a positive divisor.
    if (shifted < 0.0) {
        shifted += period;
    }
    return shifted - kPi;
}

}  // namespace

State step(const State& state, const Control& control) {
    const double distance = kTimeStep * state.speed;
    return {
        state.x + distance * std::cos(state.yaw),
        state.y + distance * std::sin(state.yaw),
        std::clamp(state.speed + kTimeStep * control.acceleration, kMinSpeed, kMaxSpeed),
        wrap_angle(state.yaw + kTimeStep * control.yaw_rate),
    };
}

std::vector<State> rollout(State initial, const std::vector<Control>& controls) {
    std::vector<State> states;
    states.reserve(controls.size() + 1);
    states.push_back(initial);
    for (const Control& control : controls) {
        states.push_back(step(states.back(), control));
    }
    return states;
}

}  // namespace case1
