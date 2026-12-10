#include "gravity_orientation.h"

#include <gtest/gtest.h>
#include <limits>

namespace rokae_ros2_control::detail {
namespace {
constexpr double half_pi = 1.5707963267948966;

TEST(GravityOrientation, LevelW2rGivesConfiguredAnglesAtSingularity) {
    for (const double roll : {-half_pi, half_pi}) {
        const auto mount = gravityQuaternion({roll, half_pi, 0.0});
        const auto target = Eigen::Quaterniond::Identity() * mount;
        const auto rpy = gravityRpy(target);
        EXPECT_NEAR(rpy[0], roll, 1e-10);
        EXPECT_NEAR(rpy[1], half_pi, 1e-10);
        EXPECT_NEAR(rpy[2], 0.0, 1e-10);
    }
}

TEST(GravityOrientation, WaistPitchComposesBeforeMountAndSurvivesRpyConversion) {
    const auto base = gravityQuaternion({0.0, 0.423, 0.0});
    for (const double roll : {-half_pi, half_pi}) {
        const auto mount = gravityQuaternion({roll, half_pi, 0.0});
        const auto target = (base * mount).normalized();
        EXPECT_LT(gravityQuaternion(gravityRpy(target)).angularDistance(target), 1e-10);
        const auto shaft = target * Eigen::Vector3d::UnitZ();
        EXPECT_NEAR(shaft.y(), -std::sin(roll), 1e-10);
        EXPECT_LT((target * Eigen::Vector3d::UnitX() -
                   base * Eigen::Vector3d(0.0, 0.0, -1.0)).norm(), 1e-10);
        Eigen::Quaterniond negative = target;
        negative.coeffs() *= -1.0;
        EXPECT_NEAR(target.angularDistance(negative), 0.0, 1e-10);
        EXPECT_NEAR(mount.angularDistance(target), 0.423, 1e-10);
    }
}

TEST(GravityOrientation, RejectsNonUnitOrNonFiniteQuaternion) {
    EXPECT_FALSE(normalizedGravityPose(Eigen::Quaterniond(0.0, 0.0, 0.0, 0.0)));
    EXPECT_FALSE(normalizedGravityPose(
        Eigen::Quaterniond(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0)));
    ASSERT_TRUE(normalizedGravityPose(Eigen::Quaterniond(1.001, 0.0, 0.0, 0.0)));
    EXPECT_NEAR(normalizedGravityPose(Eigen::Quaterniond(1.001, 0.0, 0.0, 0.0))->norm(), 1.0, 1e-10);
}
using namespace std::chrono_literals;

GravityObservation observation(std::chrono::milliseconds time, double pitch = 0.0) {
    return {gravityQuaternion({0.0, pitch, 0.0}),
            std::chrono::duration_cast<std::chrono::nanoseconds>(time + 1s).count(),
            GravityStartupGate::Clock::time_point{} + time};
}

TEST(GravityStartupGate, AcceptsOnlyAfterSustainedFreshStableObservations) {
    GravityStartupGate gate;
    for (const auto time : {0ms, 100ms, 200ms, 300ms}) {
        const auto o = observation(time, 0.0001 * (time.count() % 3));
        gate.observe(o, o.stamp_ns);
        EXPECT_EQ(gate.ready(o.stamp_ns, o.received).has_value(), time == 300ms);
    }
    const auto o = observation(510ms);
    EXPECT_FALSE(gate.ready(o.stamp_ns, o.received));
}

TEST(GravityStartupGate, RejectsReplaysAndStaleOrFutureStamps) {
    GravityStartupGate gate;
    const auto first = observation(0ms);
    for (const auto time : {0ms, 100ms, 200ms, 300ms}) {
        auto repeated = observation(time);
        const auto now_ns = repeated.stamp_ns;
        repeated.stamp_ns = first.stamp_ns;
        gate.observe(repeated, now_ns);
        EXPECT_FALSE(gate.ready(now_ns, repeated.received));
    }
    EXPECT_FALSE(gravityStampFresh(first.stamp_ns + 1, first.stamp_ns));
    EXPECT_FALSE(gravityStampFresh(0, first.stamp_ns));
}

TEST(GravityStartupGate, GapAndTiltJumpRestartStabilityWindow) {
    GravityStartupGate gate;
    const auto feed = [&gate](auto time, double pitch) {
        const auto o = observation(time, pitch);
        gate.observe(o, o.stamp_ns);
        return gate.ready(o.stamp_ns, o.received).has_value();
    };
    EXPECT_FALSE(feed(0ms, 0));
    EXPECT_FALSE(feed(100ms, 0));
    EXPECT_FALSE(feed(200ms, 0));
    EXPECT_FALSE(feed(450ms, 0));   // Reception gap resets the window.
    EXPECT_FALSE(feed(550ms, 0));
    EXPECT_FALSE(feed(650ms, 0.03));  // More than one degree.
    EXPECT_FALSE(feed(750ms, 0.03));
    EXPECT_FALSE(feed(850ms, 0.03));
    EXPECT_TRUE(feed(950ms, 0.03));
}
}  // namespace
}  // namespace rokae_ros2_control::detail
