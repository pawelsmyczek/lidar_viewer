#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"
#include "lidar_viewer/slam/LidarOdometry.h"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::types::PointCloudWithNormals;
using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::linalg::Point3D;
using lidar_viewer::linalg::Vector3D;
using lidar_viewer::slam::IcpMethod;
using lidar_viewer::slam::LidarOdometry;
using lidar_viewer::slam::OdometryParams;
using lidar_viewer::slam::StepOutcome;
using lidar_viewer::slam::Timestamp;
using namespace std::chrono_literals;

namespace
{

Point3D<float> point(const double x, const double y, const double z)
{
    return Point3D<float>{std::array<float, 3>{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}};
}

Vector3D<double> vec(const double x, const double y, const double z)
{
    return Vector3D<double>{std::array<double, 3>{x, y, z}};
}

Timestamp at(const int milliseconds)
{
    return Timestamp{} + std::chrono::milliseconds{milliseconds};
}

/// the scene, fixed in the world: a wall in front, a wall at the side, a floor; with normals
const PointCloudWithNormals& world()
{
    static const PointCloudWithNormals scene = []
    {
        PointCloudWithNormals s;
        constexpr double step = 0.02;
        for (double x = -0.8; x <= 0.8; x += step) { for (double y = -0.5; y <= 0.5; y += step)
        { s.points.push_back(point(x, y, 1.0)); s.normals.push_back(point(0.0, 0.0, -1.0)); } }
        for (double z = 0.3; z <= 1.0; z += step) { for (double y = -0.5; y <= 0.5; y += step)
        { s.points.push_back(point(0.6, y, z)); s.normals.push_back(point(-1.0, 0.0, 0.0)); } }
        for (double x = -0.8; x <= 0.6; x += step) { for (double z = 0.3; z <= 1.0; z += step)
        { s.points.push_back(point(x, -0.4, z)); s.normals.push_back(point(0.0, 1.0, 0.0)); } }
        return s;
    }();
    return scene;
}

PointCloudWithNormals scanAt(const Transform3D<double>& pose)
{
    const auto inverse = pose.inverse();
    PointCloudWithNormals scan;
    for (size_t i = 0; i < world().points.size(); ++i)
    {
        scan.points.push_back(Point3D<float>{inverse(Point3D<double>{world().points[i]})});
        const auto& n = world().normals[i];
        const auto rotated = inverse.rotate(vec(n[0], n[1], n[2]));
        scan.normals.push_back(point(rotated[0], rotated[1], rotated[2]));
    }
    return scan;
}

Transform3D<double> poseOf(const int k)
{
    return Transform3D<double>::fromTranslation(vec(0.02 * k, 0.0, 0.01 * k))
           * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), 0.01 * k);
}

} // namespace

TEST(LidarOdometryPlaneTest, FollowsAMotionWithPointToPlane)
{
    LidarOdometry odometry;   // point-to-plane is the default

    EXPECT_EQ(odometry.update(scanAt(poseOf(0)), at(0)).outcome, StepOutcome::First);
    for (int k = 1; k <= 5; ++k)
    {
        const auto step = odometry.update(scanAt(poseOf(k)), at(100 * k));
        EXPECT_EQ(step.outcome, StepOutcome::Accepted) << "scan " << k;
        EXPECT_TRUE(step.registered);
        EXPECT_EQ(step.icp.constrainedDimensions, 6u) << "scan " << k;
    }

    const auto pose = odometry.pose();
    EXPECT_NEAR(pose.translation()[0], poseOf(5).translation()[0], 5e-3);
    EXPECT_NEAR(pose.translation()[2], poseOf(5).translation()[2], 5e-3);
    EXPECT_NEAR(pose.rotation()(0, 2), poseOf(5).rotation()(0, 2), 3e-3);
}

TEST(LidarOdometryPlaneTest, ScansWithoutNormalsFallBackToPointToPoint)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)).points, at(0));

    const auto step = odometry.update(scanAt(poseOf(1)).points, at(100));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    EXPECT_EQ(step.icp.constrainedDimensions, 6u) << "the default of the point-to-point result";
    EXPECT_EQ(step.icp.eigenvalues[0], 0.0) << "no eigenvalues were computed";
}

TEST(LidarOdometryPlaneTest, PointToPointCanBeChosenForScansWithNormals)
{
    OdometryParams params;
    params.method = IcpMethod::PointToPoint;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));

    const auto step = odometry.update(scanAt(poseOf(1)), at(100));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    EXPECT_EQ(step.icp.eigenvalues[0], 0.0) << "the point-to-plane solver was not used";
}

TEST(LidarOdometryPlaneTest, ReferenceWithoutNormalsFallsBackToo)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)).points, at(0));   // the reference has no normals

    const auto step = odometry.update(scanAt(poseOf(1)), at(100));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    EXPECT_EQ(step.icp.eigenvalues[0], 0.0);
}

TEST(LidarOdometryPlaneTest, WarmupScansAreIgnoredAndThenTheFirstOneBecomesTheReference)
{
    OdometryParams params;
    params.warmupSeconds = 0.5;
    LidarOdometry odometry{params};

    EXPECT_EQ(odometry.update(scanAt(poseOf(0)), at(0)).outcome, StepOutcome::WarmingUp);
    EXPECT_EQ(odometry.update(scanAt(poseOf(1)), at(200)).outcome, StepOutcome::WarmingUp);
    EXPECT_EQ(odometry.update(scanAt(poseOf(2)), at(500)).outcome, StepOutcome::First);
    EXPECT_EQ(odometry.update(scanAt(poseOf(3)), at(600)).outcome, StepOutcome::Accepted);
    EXPECT_EQ(odometry.count(StepOutcome::WarmingUp), 2u);
    EXPECT_NEAR(odometry.pose().translation()[0], poseOf(3).translation()[0] - poseOf(2).translation()[0], 1e-2)
            << "poses are relative to the first scan after the warm-up";
}

TEST(LidarOdometryPlaneTest, NoWarmupByDefault)
{
    LidarOdometry odometry;

    EXPECT_EQ(odometry.update(scanAt(poseOf(0)), at(0)).outcome, StepOutcome::First);
}

} // namespace lidar_viewer::tests::units
