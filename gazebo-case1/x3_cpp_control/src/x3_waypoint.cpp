#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "velocity_frame.hpp"

namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Milliseconds = std::chrono::duration<double, std::milli>;
using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;

constexpr auto kPeriod = 100ms;
constexpr double kTargetX = 2.0;
constexpr double kTargetZ = 1.50;
constexpr double kAltitudeTolerance = 0.05;
constexpr double kPositionTolerance = 0.10;
constexpr double kHoldSeconds = 3.0;
constexpr double kGain = 0.8;
constexpr double kMaxHorizontalSpeed = 0.30;
constexpr double kMaxVerticalSpeed = 0.50;

class WaypointNode final : public rclcpp::Node {
public:
    WaypointNode() : Node("x3_cpp_waypoint") {
        command_ = create_publisher<Twist>("/x3/cmd_vel", 10);
        odometry_ = create_subscription<Odometry>(
            "/x3/odom", 10, [this](Odometry::ConstSharedPtr message) {
                latest_ = message;
                last_odom_ = Clock::now();
            });
        timer_ = create_wall_timer(kPeriod, [this] {
            const auto started = Clock::now();
            if (last_tick_) {
                const auto interval = started - *last_tick_;
                peak_interval_ms_ = std::max(peak_interval_ms_, Milliseconds(interval).count());
                if (interval >= 2 * kPeriod) {
                    ++long_intervals_;
                }
            }
            last_tick_ = started;
            control_tick(started);
            peak_callback_ms_ = std::max(
                peak_callback_ms_, Milliseconds(Clock::now() - started).count());
        });
    }

    bool done() const { return finished_; }
    bool passed() const { return passed_; }

    void stop() {
        command_->publish(Twist{});
        command_->wait_for_all_acked(1s);
        RCLCPP_INFO(get_logger(),
            "Timing: nominal_period_ms=100 peak_interval_ms=%.3f peak_callback_ms=%.3f intervals_ge_200ms=%u",
            peak_interval_ms_, peak_callback_ms_, long_intervals_);
    }

private:
    void control_tick(Clock::time_point now) {
        if (!flight_started_) {
            if (!latest_ || command_->get_subscription_count() == 0) {
                if (now - created_ >= 8s) {
                    fail("X3 odometry or command bridge unavailable");
                }
                return;
            }
            flight_started_ = now;
            first_sim_time_ = rclcpp::Time(latest_->header.stamp).seconds();
            RCLCPP_INFO(get_logger(), "Start z=%.3f m", latest_->pose.pose.position.z);
        }
        if (now - last_odom_ > 500ms) {
            fail("X3 odometry stopped updating");
            return;
        }
        if (now - *flight_started_ >= 45s) {
            fail("X3 did not reach the waypoint within 45 seconds");
            return;
        }

        const auto& pose = latest_->pose.pose;
        const auto& position = pose.position;
        const double sim_time = rclcpp::Time(latest_->header.stamp).seconds();
        const double error_z = kTargetZ - position.z;
        const double error_x = kTargetX - position.x;
        const double error_y = -position.y;
        const double error_xy = std::hypot(error_x, error_y);

        Twist command;
        const double vz = std::clamp(kGain * error_z, -kMaxVerticalSpeed, kMaxVerticalSpeed);
        command.linear.z = vz;
        if (translating_) {
            const double scale = std::max(1.0, kGain * error_xy / kMaxHorizontalSpeed);
            command.linear = x3::to_body_velocity(
                pose.orientation, kGain * error_x / scale, kGain * error_y / scale, vz);
            overshoot_ = std::max(overshoot_, position.x - kTargetX);
        }
        command_->publish(command);

        if (std::abs(error_z) > kAltitudeTolerance ||
            (translating_ && error_xy > kPositionTolerance)) {
            in_band_since_.reset();
            return;
        }
        if (!in_band_since_) {
            in_band_since_ = sim_time;
            return;
        }
        if (sim_time - *in_band_since_ < kHoldSeconds) {
            return;
        }
        if (!translating_) {
            translating_ = true;
            in_band_since_.reset();
            RCLCPP_INFO(get_logger(), "Altitude stable; moving toward (2.00, 0.00, 1.50) m");
            return;
        }

        const auto& velocity = latest_->twist.twist.linear;
        RCLCPP_INFO(get_logger(),
            "PASS: x=%.4f y=%.4f z=%.4f m; xy_error=%.4f m overshoot_x=%.4f m final_speed=%.4f m/s sim_s=%.3f",
            position.x, position.y, position.z, error_xy, overshoot_,
            std::hypot(velocity.x, velocity.y, velocity.z), sim_time - first_sim_time_);
        passed_ = true;
        finished_ = true;
    }

    void fail(const char* message) {
        RCLCPP_ERROR(get_logger(), "%s", message);
        finished_ = true;
    }

    rclcpp::Publisher<Twist>::SharedPtr command_;
    rclcpp::Subscription<Odometry>::SharedPtr odometry_;
    rclcpp::TimerBase::SharedPtr timer_;
    Odometry::ConstSharedPtr latest_;
    const Clock::time_point created_ = Clock::now();
    Clock::time_point last_odom_{};
    std::optional<Clock::time_point> flight_started_;
    std::optional<Clock::time_point> last_tick_;
    std::optional<double> in_band_since_;
    double first_sim_time_ = 0.0;
    double overshoot_ = 0.0;
    double peak_interval_ms_ = 0.0;
    double peak_callback_ms_ = 0.0;
    unsigned long_intervals_ = 0;
    bool translating_ = false;
    bool passed_ = false;
    bool finished_ = false;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WaypointNode>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !node->done()) {
        executor.spin_once(100ms);
    }
    if (rclcpp::ok()) {
        node->stop();
        rclcpp::shutdown();
    }
    return node->passed() ? 0 : 1;
}
