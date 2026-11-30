#include "dynamics.hpp"

#include <cstddef>

extern "C" int case1_prediction_rollout(const double* initial, const double* controls,
                                        std::size_t horizon, double* output) noexcept {
    constexpr std::size_t kHorizon = 8;
    if (!initial || !controls || !output || horizon != kHorizon) {
        return 1;
    }

    case1::State state{initial[0], initial[1], initial[2], initial[3]};
    for (std::size_t index = 0; index <= horizon; ++index) {
        *output++ = state.x;
        *output++ = state.y;
        *output++ = state.speed;
        *output++ = state.yaw;
        if (index < horizon) {
            state = case1::step(state, {controls[2 * index], controls[2 * index + 1]});
        }
    }
    return 0;
}
