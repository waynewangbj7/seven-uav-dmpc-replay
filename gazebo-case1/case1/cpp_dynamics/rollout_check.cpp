#include "dynamics.hpp"

#include <iomanip>
#include <iostream>
#include <limits>

int main() {
    case1::State initial{};
    int count = 0;
    if (!(std::cin >> initial.x >> initial.y >> initial.speed >> initial.yaw >> count) ||
        count < 0) {
        return 1;
    }

    std::vector<case1::Control> controls(count);
    for (auto& control : controls) {
        if (!(std::cin >> control.acceleration >> control.yaw_rate)) {
            return 1;
        }
    }

    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (const auto& state : case1::rollout(initial, controls)) {
        std::cout << state.x << ' ' << state.y << ' ' << state.speed << ' ' << state.yaw
                  << '\n';
    }
}
