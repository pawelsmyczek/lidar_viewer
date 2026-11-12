#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"
#include "lidar_viewer/slam/LidarMapper.h"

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
using lidar_viewer::slam::LidarMapper;
using lidar_viewer::slam::MapperParams;
using lidar_viewer::slam::StepOutcome;
using lidar_viewer::slam::Timestamp;

namespace
{

constexpr double Pi = 3.14159265358979323846;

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

/// A room 3 m x 3 m with the floor 0.8 m below and the ceiling 1.0 m above the origin, as surfaces with the
/// normals pointing into the room; with a few things in it which break the symmetry (a column and a cabinet).
const PointCloudWithNormals& room()
{
    static const PointCloudWithNormals scene = []
    {
        PointCloudWithNormals s;
        constexpr double step = 0.05;
        const auto add = [&s](const double x, const double y, const double z, const double nx, const double ny, const double nz)
        {
            s.points.push_back(point(x, y, z));
            s.normals.push_back(point(nx, ny, nz));
        };
        for (double a = -1.5; a <= 1.5; a += step)
        {
            for (double y = -0.8; y <= 1.0; y += step)
            {
                add(a, y, 1.5, 0, 0, -1);    // the walls
                add(a, y, -1.5, 0, 0, 1);
                add(1.5, y, a, -1, 0, 0);
                add(-1.5, y, a, 1, 0, 0);
            }
            for (double b = -1.5; b <= 1.5; b += step)
            {
                add(a, -0.8, b, 0, 1, 0);    // the floor
                add(a, 1.0, b, 0, -1, 0);    // the ceiling
            }
        }
        // a cabinet against the wall z = 1.5: its front 0.4 m in front of the wall, x from 0.2 to 1.0
        for (double x = 0.2; x <= 1.0; x += step) { for (double y = -0.8; y <= 0.2; y += step) { add(x, y, 1.1, 0, 0, -1); } }
        // a column in the corner x = -1.5, z = -1.5: its two faces
        for (double y = -0.8; y <= 1.0; y += step)
        {
            for (double t = 0.0; t <= 0.4; t += step)
            {
                add(-1.1, y, -1.5 + t, 1, 0, 0);
                add(-1.5 + t, y, -1.1, 0, 0, 1);
            }
        }
        return s;
    }();
    return scene;
}

/// What a sensor with the pose `pose` in the room sees: the points and normals within its field of view (55 degrees
/// to each side, 30 up and down) and range (2 m), in the frame of the sensor.
PointCloudWithNormals scanAt(const Transform3D<double>& pose)
{
    const auto inverse = pose.inverse();
    PointCloudWithNormals scan;
    for (size_t i = 0; i < room().points.size(); ++i)
    {
        const auto p = inverse(Point3D<double>{room().points[i]});
        const double range = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
        const double azimuth = std::atan2(p[0], p[2]);
        const double elevation = std::atan2(p[1], std::hypot(p[0], p[2]));
        if (range > 2.0 || range < 0.1 || std::abs(azimuth) > 55.0 * Pi / 180.0 || std::abs(elevation) > 30.0 * Pi / 180.0)
        {
            continue;
        }
        const auto& n = room().normals[i];
        const auto turned = inverse.rotate(vec(n[0], n[1], n[2]));
        scan.points.push_back(Point3D<float>{p});
        scan.normals.push_back(point(turned[0], turned[1], turned[2]));
    }
    return scan;
}

Transform3D<double> yawedBy(const double degrees)
{
    return Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), degrees * Pi / 180.0);
}

/// a mapper for the small synthetic room: coarser voxels and fewer points than for the sensor
MapperParams roomParams()
{
    MapperParams params;
    params.map.voxelSize = 0.05;
    params.subsample = 2;
    params.minPoints = 200;
    return params;
}

double angleOf(const Transform3D<double>& transform)
{
    return lidar_viewer::geometry::functions::detail::rotationAngle(transform.rotation()) * 180.0 / Pi;
}

} // namespace

TEST(LidarMapperTest, FirstScanBecomesTheStartOfTheMapAtTheOrigin)
{
    LidarMapper mapper{roomParams()};

    const auto step = mapper.update(scanAt({}), at(0));

    EXPECT_EQ(step.outcome, StepOutcome::First);
    EXPECT_GT(step.inserted, 500u);
    EXPECT_GT(mapper.map().size(), 100u);
    EXPECT_EQ(angleOf(mapper.pose()), 0.0);
    EXPECT_EQ(mapper.trajectory().size(), 1u);
}

TEST(LidarMapperTest, StandingStillKeepsThePoseAndAcceptsTheScans)
{
    LidarMapper mapper{roomParams()};
    mapper.update(scanAt({}), at(0));

    for (int k = 1; k <= 5; ++k)
    {
        const auto step = mapper.update(scanAt({}), at(100 * k));
        EXPECT_EQ(step.outcome, StepOutcome::Accepted) << "scan " << k;
        EXPECT_TRUE(step.registered);
        EXPECT_LT(step.speed, 0.01);
    }

    EXPECT_LT(linalg::norm(mapper.pose().translation()), 2e-3);
    EXPECT_LT(angleOf(mapper.pose()), 0.2);
}

TEST(LidarMapperTest, FollowsATranslationAndTurnWithoutDrift)
{
    LidarMapper mapper{roomParams()};
    mapper.update(scanAt({}), at(0));
    Transform3D<double> truth;

    for (int k = 1; k <= 12; ++k)
    {
        truth = Transform3D<double>::fromTranslation(vec(0.015 * k, 0.0, -0.01 * k)) * yawedBy(1.0 * k);
        const auto step = mapper.update(scanAt(truth), at(100 * k));
        ASSERT_EQ(step.outcome, StepOutcome::Accepted) << "scan " << k;
    }

    EXPECT_NEAR(mapper.pose().translation()[0], truth.translation()[0], 5e-3);
    EXPECT_NEAR(mapper.pose().translation()[2], truth.translation()[2], 5e-3);
    EXPECT_LT(angleOf(mapper.pose() * truth.inverse()), 0.3);
}

TEST(LidarMapperTest, TurningAFullCircleInPlaceReturnsToTheStart)
{
    LidarMapper mapper{roomParams()};
    constexpr int steps = 60;   // 6 degrees each
    mapper.update(scanAt({}), at(0));

    for (int k = 1; k <= steps; ++k)
    {
        const auto step = mapper.update(scanAt(yawedBy(6.0 * k)), at(100 * k));
        ASSERT_EQ(step.outcome, StepOutcome::Accepted) << "scan " << k << " icp status " << static_cast<int>(step.icp.status)
                                                       << " rmse " << step.icp.rmse << " inliers " << step.icp.inliers;
        if (k == steps / 2)
        {
            EXPECT_LT(angleOf(mapper.pose() * yawedBy(180.0).inverse()), 1.0) << "half way round";
        }
    }

    EXPECT_LT(angleOf(mapper.pose()), 1.0) << "a full circle is no rotation";
    EXPECT_LT(linalg::norm(mapper.pose().translation()), 0.02);
    EXPECT_EQ(mapper.trajectory().size(), static_cast<size_t>(steps) + 1);
    EXPECT_GT(mapper.map().size(), 2000u) << "the whole room is in the map";
}

TEST(LidarMapperTest, WarmupScansAreIgnored)
{
    MapperParams params = roomParams();
    params.warmupSeconds = 0.5;
    LidarMapper mapper{params};

    EXPECT_EQ(mapper.update(scanAt({}), at(0)).outcome, StepOutcome::WarmingUp);
    EXPECT_EQ(mapper.update(scanAt({}), at(300)).outcome, StepOutcome::WarmingUp);
    EXPECT_TRUE(mapper.map().empty());
    EXPECT_EQ(mapper.update(scanAt({}), at(500)).outcome, StepOutcome::First);
    EXPECT_EQ(mapper.count(StepOutcome::WarmingUp), 2u);
}

TEST(LidarMapperTest, ScanWithFewPointsIsSkipped)
{
    LidarMapper mapper{roomParams()};
    PointCloudWithNormals sparse;
    sparse.points.assign(50, point(0, 0, 1));
    sparse.normals.assign(50, point(0, 0, -1));

    const auto step = mapper.update(sparse, at(0));

    EXPECT_EQ(step.outcome, StepOutcome::SkippedSparse);
    EXPECT_TRUE(mapper.map().empty());
    EXPECT_EQ(mapper.update(scanAt({}), at(100)).outcome, StepOutcome::First) << "a skipped scan does not start the map";
}

TEST(LidarMapperTest, PointsWithoutNormalsDoNotCount)
{
    LidarMapper mapper{roomParams()};
    auto scan = scanAt({});
    scan.normals.assign(scan.points.size(), point(0, 0, 0));

    EXPECT_EQ(mapper.update(scan, at(0)).outcome, StepOutcome::SkippedSparse);
}

TEST(LidarMapperTest, TimestampWhichDoesNotIncreaseIsRejected)
{
    LidarMapper mapper{roomParams()};
    mapper.update(scanAt({}), at(100));

    EXPECT_EQ(mapper.update(scanAt({}), at(100)).outcome, StepOutcome::BadTimestamp);
    EXPECT_EQ(mapper.update(scanAt({}), at(50)).outcome, StepOutcome::BadTimestamp);
    EXPECT_EQ(mapper.update(scanAt({}), at(200)).outcome, StepOutcome::Accepted);
}

TEST(LidarMapperTest, ScanFromAnotherPlaceIsRejectedAndDoesNotChangeTheMap)
{
    LidarMapper mapper{roomParams()};
    mapper.update(scanAt({}), at(0));
    const auto voxelsBefore = mapper.map().size();
    // the sensor appears 0.8 m away and turned by 90 degrees: nothing like the last pose, and too fast
    const auto elsewhere = Transform3D<double>::fromTranslation(vec(0.6, 0.0, -0.4)) * yawedBy(90.0);

    const auto step = mapper.update(scanAt(elsewhere), at(100));

    EXPECT_NE(step.outcome, StepOutcome::Accepted);
    EXPECT_EQ(step.inserted, 0u);
    EXPECT_EQ(mapper.map().size(), voxelsBefore);
    EXPECT_EQ(angleOf(mapper.pose()), 0.0) << "the pose stays";
    EXPECT_EQ(mapper.trajectory().size(), 1u);
}

TEST(LidarMapperTest, SpeedLimitRejectsAJump)
{
    MapperParams params = roomParams();
    params.maxSpeed = 0.1;   // m/s
    LidarMapper mapper{params};
    mapper.update(scanAt({}), at(0));

    // 0.05 m in 0.1 s is 0.5 m/s
    const auto step = mapper.update(scanAt(Transform3D<double>::fromTranslation(vec(0.05, 0.0, 0.0))), at(100));

    EXPECT_EQ(step.outcome, StepOutcome::RejectedMotion);
    EXPECT_GT(step.speed, 0.3);
    EXPECT_EQ(mapper.trajectory().size(), 1u);
}

TEST(LidarMapperTest, MatchingIsWidenedAfterSeveralRejections)
{
    MapperParams params = roomParams();
    params.icp.maxCorrespondenceDistance = 0.04;   // too short to find the way back from 0.17 m (and below the 1.5 voxels, so
                                                   // the mapper uses 1.5 voxels: 0.075 m, still too short)
    params.widenAfterRejections = 2;
    params.widenedMatchingDistance = 0.4;
    params.maxSpeed = 10.0;
    LidarMapper mapper{params};
    mapper.update(scanAt({}), at(0));
    // every surface of the room is displaced from its place in the map, along its normal too (a shift along a wall
    // would not be seen at all)
    const auto far = Transform3D<double>::fromTranslation(vec(0.12, 0.10, 0.12));

    std::vector<bool> widened;
    StepOutcome last = StepOutcome::SkippedSparse;
    for (int k = 1; k <= 6; ++k)
    {
        const auto step = mapper.update(scanAt(far), at(100 * k));
        widened.push_back(step.widened);
        last = step.outcome;
        if (last == StepOutcome::Accepted) { break; }
    }

    EXPECT_FALSE(widened.front()) << "the first attempts use the short distance";
    EXPECT_TRUE(widened.back()) << "the later ones the widened one";
    EXPECT_EQ(last, StepOutcome::Accepted) << "and find the way back";
    EXPECT_NEAR(mapper.pose().translation()[0], 0.12, 0.01);
    EXPECT_NEAR(mapper.pose().translation()[2], 0.12, 0.01);
    // (the vertical shift is not checked: the walls do not say how high the sensor is, and the floor is hardly in view)
}

TEST(LidarMapperTest, InsertEveryAddsOnlyEveryNthAcceptedScan)
{
    MapperParams params = roomParams();
    params.insertEvery = 3;
    LidarMapper mapper{params};
    mapper.update(scanAt({}), at(0));

    std::vector<size_t> inserted;
    for (int k = 1; k <= 6; ++k) { inserted.push_back(mapper.update(scanAt({}), at(100 * k)).inserted); }

    for (int k = 1; k <= 6; ++k)
    {
        if (k % 3 == 0) { EXPECT_GT(inserted[k - 1], 0u) << "scan " << k; }
        else { EXPECT_EQ(inserted[k - 1], 0u) << "scan " << k; }
    }
}

TEST(LidarMapperTest, OutcomesAreCounted)
{
    LidarMapper mapper{roomParams()};
    mapper.update(scanAt({}), at(0));
    mapper.update(scanAt({}), at(100));
    mapper.update(scanAt({}), at(100));

    EXPECT_EQ(mapper.count(StepOutcome::First), 1u);
    EXPECT_EQ(mapper.count(StepOutcome::Accepted), 1u);
    EXPECT_EQ(mapper.count(StepOutcome::BadTimestamp), 1u);
}

} // namespace lidar_viewer::tests::units
