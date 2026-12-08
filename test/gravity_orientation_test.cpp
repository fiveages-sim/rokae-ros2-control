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
}  // namespace
}  // namespace rokae_ros2_control::detail
