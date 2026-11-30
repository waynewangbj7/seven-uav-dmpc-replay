#include "x3_prediction.hpp"

// The caller supplies row-major control and state arrays and owns all buffers.
extern "C" int x3_prediction_rollout(const double* initial, const double* controls,
                                     std::size_t horizon, double* output) noexcept {
    namespace prediction = x3::prediction;
    if (!initial || !controls || !output || horizon != prediction::kHorizon) {
        return 1;
    }

    const prediction::State state{initial[0], initial[1], initial[2], initial[3]};
    prediction::ControlSequence sequence{};
    for (std::size_t index = 0; index < sequence.size(); ++index) {
        sequence[index] = {controls[2 * index], controls[2 * index + 1]};
    }
    for (const auto& predicted : prediction::rollout(state, sequence)) {
        *output++ = predicted.x;
        *output++ = predicted.y;
        *output++ = predicted.speed;
        *output++ = predicted.yaw;
    }
    return 0;
}
