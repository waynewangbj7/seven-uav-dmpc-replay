#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "x3_prediction.hpp"

namespace {

using std_msgs::msg::Float64MultiArray;
namespace prediction = x3::prediction;
constexpr std::size_t kAircraftCount = 2;
constexpr std::size_t kStateSize = 4;
constexpr std::size_t kAircraftSize = kStateSize + 2 * prediction::kHorizon
    + kStateSize * (prediction::kHorizon + 1);

class PredictionAudit final : public rclcpp::Node {
public:
    PredictionAudit() : Node("x3_prediction_audit") {
        input_ = create_subscription<Float64MultiArray>(
            "/x3_pair/prediction_audit", rclcpp::QoS(20).best_effort(),
            [this](const Float64MultiArray& message) { compare(message); });
        std::cout << "cycle,x_error_m,y_error_m,speed_error_m_s,yaw_error_rad" << std::endl;
        std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    }

private:
    void compare(const Float64MultiArray& message) {
        const auto& data = message.data;
        if (data.size() != 1 + kAircraftCount * kAircraftSize) {
            RCLCPP_ERROR(get_logger(), "Unexpected prediction audit size: %zu", data.size());
            return;
        }

        std::array<double, kStateSize> max_error{};
        std::size_t offset = 1;
        for (std::size_t aircraft = 0; aircraft < kAircraftCount; ++aircraft) {
            const prediction::State initial{
                data[offset], data[offset + 1], data[offset + 2], data[offset + 3]};
            offset += kStateSize;
            prediction::ControlSequence controls{};
            for (auto& control : controls) {
                control = {data[offset], data[offset + 1]};
                offset += 2;
            }
            for (const auto& state : prediction::rollout(initial, controls)) {
                const std::array<double, kStateSize> predicted{state.x, state.y, state.speed, state.yaw};
                for (std::size_t index = 0; index < predicted.size(); ++index) {
                    const double error = std::abs(predicted[index] - data[offset++]);
                    max_error[index] = std::isfinite(error)
                        ? std::max(max_error[index], error)
                        : std::numeric_limits<double>::infinity();
                }
            }
        }
        std::cout << data.front();
        for (const double error : max_error) {
            std::cout << ',' << error;
        }
        std::cout << std::endl;
    }

    rclcpp::Subscription<Float64MultiArray>::SharedPtr input_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PredictionAudit>());
    rclcpp::shutdown();
}
