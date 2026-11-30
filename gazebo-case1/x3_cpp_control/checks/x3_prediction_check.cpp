#include "x3_prediction.hpp"

#include <iomanip>
#include <iostream>
#include <limits>

int main() {
    x3::prediction::State initial{};
    if (!(std::cin >> initial.x >> initial.y >> initial.speed >> initial.yaw)) {
        return 1;
    }

    x3::prediction::ControlSequence controls{};
    for (auto& control : controls) {
        if (!(std::cin >> control.speed_command >> control.yaw_rate)) {
            return 1;
        }
    }

    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (const auto& state : x3::prediction::rollout(initial, controls)) {
        std::cout << state.x << ' ' << state.y << ' ' << state.speed << ' ' << state.yaw << '\n';
    }
}
