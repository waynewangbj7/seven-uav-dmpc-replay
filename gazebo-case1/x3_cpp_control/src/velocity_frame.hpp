#pragma once

#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>

namespace x3 {

inline geometry_msgs::msg::Vector3 to_body_velocity(
    const geometry_msgs::msg::Quaternion& q, double x, double y, double z) {
    // Apply the inverse of the unit body-to-world attitude quaternion.
    const double cx = q.y * z - q.z * y;
    const double cy = q.z * x - q.x * z;
    const double cz = q.x * y - q.y * x;
    geometry_msgs::msg::Vector3 velocity;
    velocity.x = x + 2.0 * (q.y * cz - q.z * cy - q.w * cx);
    velocity.y = y + 2.0 * (q.z * cx - q.x * cz - q.w * cy);
    velocity.z = z + 2.0 * (q.x * cy - q.y * cx - q.w * cz);
    return velocity;
}

}  // namespace x3
