#pragma once

#include <Eigen/Geometry>

#include <array>
#include <chrono>
#include <cstdint>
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


inline constexpr auto kGravityPoseMaxAge = std::chrono::milliseconds(250);

struct GravityObservation {
    Eigen::Quaterniond orientation;
    std::int64_t stamp_ns;
    std::chrono::steady_clock::time_point received;
};

inline bool gravityStampFresh(std::int64_t stamp_ns, std::int64_t now_ns) {
    return stamp_ns > 0 && stamp_ns <= now_ns &&
           now_ns - stamp_ns <=
               std::chrono::duration_cast<std::chrono::nanoseconds>(kGravityPoseMaxAge).count();
}

class GravityStartupGate {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr auto kWindow = std::chrono::milliseconds(250);
    static constexpr auto kMaxGap = std::chrono::milliseconds(200);
    static constexpr auto kWindowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(kWindow).count();
    static constexpr auto kMaxGapNs = std::chrono::duration_cast<std::chrono::nanoseconds>(kMaxGap).count();
    static constexpr unsigned kMinSamples = 4;
    static constexpr double kMaxAngle = 0.017453292519943295;  // 1 degree

    void reset() {
        first_.reset();
        latest_.reset();
        count_ = 0;
    }

    void observe(GravityObservation sample, std::int64_t now_ns) {
        if (!gravityStampFresh(sample.stamp_ns, now_ns)) {
            reset();
            return;
        }
        if (latest_ && sample.stamp_ns <= latest_->stamp_ns) return;
        if (!latest_ || sample.received - latest_->received > kMaxGap ||
            sample.stamp_ns - latest_->stamp_ns > kMaxGapNs ||
            first_->orientation.angularDistance(sample.orientation) > kMaxAngle) {
            first_ = sample;
            count_ = 0;
        }
        latest_ = sample;
        if (count_ < kMinSamples) ++count_;
    }

    std::optional<GravityObservation> ready(std::int64_t now_ns, Clock::time_point now) const {
        if (count_ < kMinSamples || latest_->received - first_->received < kWindow ||
            latest_->stamp_ns - first_->stamp_ns < kWindowNs ||
            now - latest_->received > kMaxGap || !gravityStampFresh(latest_->stamp_ns, now_ns)) {
            return std::nullopt;
        }
        return latest_;
    }

private:
    std::optional<GravityObservation> first_;
    std::optional<GravityObservation> latest_;
    unsigned count_{0};
};

}  // namespace rokae_ros2_control::detail
