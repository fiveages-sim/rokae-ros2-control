#pragma once

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <optional>

namespace rokae_ros2_control::detail {

inline Eigen::Quaterniond gravityQuaternion(const std::array<double, 3>& rpy) {
    return Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
           Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX());
}

inline std::optional<Eigen::Quaterniond> normalizedGravityPose(Eigen::Quaterniond q) {
    if (!q.coeffs().allFinite() || std::abs(q.squaredNorm() - 1.0) > 0.01) {
        return std::nullopt;
    }
    return q.normalized();
}

inline std::array<double, 3> gravityRpy(const Eigen::Quaterniond& q) {
    const Eigen::Matrix3d r = q.toRotationMatrix();
    const double cos_pitch = std::hypot(r(0, 0), r(1, 0));
    const double pitch = std::atan2(-r(2, 0), cos_pitch);
    if (cos_pitch < 1e-9) {
        // At pitch +/- pi/2 roll and yaw are coupled. Choose yaw = 0.
        return {std::atan2(-r(1, 2), r(1, 1)), pitch, 0.0};
    }
    return {std::atan2(r(2, 1), r(2, 2)), pitch, std::atan2(r(1, 0), r(0, 0))};
}

}  // namespace rokae_ros2_control::detail
