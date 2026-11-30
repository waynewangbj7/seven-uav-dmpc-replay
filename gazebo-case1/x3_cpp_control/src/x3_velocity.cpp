#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "velocity_frame.hpp"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;

constexpr auto kTimeout = 500ms;

class VelocityNode final : public rclcpp::Node {
public:
    VelocityNode() : Node("x3_velocity"),
        speed_limit_(declare_parameter("max_horizontal_speed", 0.30)) {
        if (!std::isfinite(speed_limit_) || speed_limit_ <= 0.0) {
            throw std::invalid_argument("max_horizontal_speed must be positive and finite");
        }
        command_ = create_publisher<Twist>("cmd_vel", 10);
        odometry_ = create_subscription<Odometry>("odom", 10, [this](Odometry::ConstSharedPtr msg) {
            latest_ = msg;
            last_odom_ = Clock::now();
        });
        reference_ = create_subscription<Twist>("cmd_vel_world", 10, [this](const Twist& msg) {
            apply_reference(msg);
        });
        timer_ = create_wall_timer(100ms, [this] {
            const auto now = Clock::now();
            if (active_ && (now - last_odom_ > kTimeout || now - last_reference_ > kTimeout)) {
                command_->publish(Twist{});
                active_ = false;
                RCLCPP_WARN(get_logger(), "Input stream stopped; published zero velocity");
            }
        });
        RCLCPP_INFO(get_logger(), "Velocity interface for %s at %.2f m/s",
            get_namespace(), speed_limit_);
    }

private:
    void apply_reference(const Twist& reference) {
        last_reference_ = Clock::now();
        if (!latest_ || latest_->header.frame_id != "world" ||
            last_reference_ - last_odom_ > kTimeout) {
            command_->publish(Twist{});
            active_ = false;
            return;
        }

        Twist command;
        const auto& velocity = reference.linear;
        const double scale = std::max(1.0, std::hypot(velocity.x, velocity.y) / speed_limit_);
        command.linear = x3::to_body_velocity(
            latest_->pose.pose.orientation, velocity.x / scale, velocity.y / scale, velocity.z);
        command.angular = reference.angular;
        command_->publish(command);
        active_ = true;
    }

    const double speed_limit_;
    rclcpp::Publisher<Twist>::SharedPtr command_;
    rclcpp::Subscription<Odometry>::SharedPtr odometry_;
    rclcpp::Subscription<Twist>::SharedPtr reference_;
    rclcpp::TimerBase::SharedPtr timer_;
    Odometry::ConstSharedPtr latest_;
    Clock::time_point last_odom_{};
    Clock::time_point last_reference_{};
    bool active_ = false;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VelocityNode>());
    rclcpp::shutdown();
}
