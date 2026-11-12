#include "lidar_viewer/geometry/types/VoxelMap.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <random>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::types::PointCloudWithNormals;
using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::geometry::types::VoxelMap;
using lidar_viewer::geometry::types::VoxelMapParams;
using lidar_viewer::linalg::Point3D;
using lidar_viewer::linalg::Vector3D;

namespace
{

Point3D<double> pt(const double x, const double y, const double z)
{
    return Point3D<double>{std::array<double, 3>{x, y, z}};
}

Point3D<float> ptf(const double x, const double y, const double z)
{
    return Point3D<float>{std::array<float, 3>{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}};
}

Vector3D<double> vec(const double x, const double y, const double z)
{
    return Vector3D<double>{std::array<double, 3>{x, y, z}};
}

/// a map in which a single observation makes a voxel reliable
VoxelMapParams trusting(const double voxelSize = 0.02)
{
    VoxelMapParams params;
    params.voxelSize = voxelSize;
    params.minCount = 1;
    return params;
}

} // namespace

TEST(VoxelMapTest, NewMapIsEmpty)
{
    const VoxelMap map;

    EXPECT_TRUE(map.empty());
    EXPECT_EQ(map.size(), 0u);
    EXPECT_FALSE(map.nearest(ptf(0, 0, 0), 1.f).has_value());
    EXPECT_TRUE(map.toPointCloud().points.empty());
    EXPECT_EQ(map.find(pt(0, 0, 0)), nullptr);
}

TEST(VoxelMapTest, InsertedPointIsFound)
{
    VoxelMap map{trusting()};

    EXPECT_TRUE(map.insert(pt(0.505, 0.0, 1.0), vec(0, 0, -1)));

    EXPECT_EQ(map.size(), 1u);
    const auto found = map.nearest(ptf(0.51, 0.0, 1.0), 0.1f);
    ASSERT_TRUE(found.has_value());
    EXPECT_NEAR(found->point[0], 0.505f, 1e-6f);
    EXPECT_NEAR(found->normal[2], -1.f, 1e-6f);
    EXPECT_NEAR(found->distance, 0.005f, 1e-6f);
    EXPECT_EQ(found->count, 1u);
}

TEST(VoxelMapTest, PointsInTheSameVoxelAreAveraged)
{
    VoxelMap map{trusting(0.1)};
    map.insert(pt(0.01, 0.02, 0.03), vec(0, 0, -1));
    map.insert(pt(0.03, 0.04, 0.05), vec(0, 0, -1));
    map.insert(pt(0.05, 0.06, 0.07), vec(0, 0, -1));

    EXPECT_EQ(map.size(), 1u);
    const auto* voxel = map.find(pt(0.02, 0.02, 0.02));
    ASSERT_NE(voxel, nullptr);
    EXPECT_EQ(voxel->count, 3u);
    EXPECT_NEAR(voxel->mean[0], 0.03, 1e-12);
    EXPECT_NEAR(voxel->mean[1], 0.04, 1e-12);
    EXPECT_NEAR(voxel->mean[2], 0.05, 1e-12);
}

TEST(VoxelMapTest, PointsInDifferentVoxelsAreKeptApart)
{
    VoxelMap map{trusting(0.1)};
    map.insert(pt(0.05, 0.05, 0.05), vec(0, 0, -1));
    map.insert(pt(0.15, 0.05, 0.05), vec(0, 0, -1));   // the next voxel along x
    map.insert(pt(0.05, 0.05, 1.05), vec(0, 0, -1));

    EXPECT_EQ(map.size(), 3u);
}

TEST(VoxelMapTest, NegativeCoordinatesGetTheirOwnVoxelsOnEachSideOfZero)
{
    VoxelMap map{trusting(0.1)};
    map.insert(pt(-0.001, 0.05, 0.05), vec(0, 0, -1));
    map.insert(pt(0.001, 0.05, 0.05), vec(0, 0, -1));

    EXPECT_EQ(map.size(), 2u) << "the voxels are [-0.1, 0) and [0, 0.1), not one voxel around the origin";
    EXPECT_NE(map.find(pt(-0.05, 0.05, 0.05)), nullptr);
    EXPECT_NE(map.find(pt(0.05, 0.05, 0.05)), nullptr);
    EXPECT_EQ(map.find(pt(-0.15, 0.05, 0.05)), nullptr);
}

TEST(VoxelMapTest, VoxelNeedsEnoughObservationsToBeReliable)
{
    VoxelMapParams params;
    params.minCount = 3;
    VoxelMap map{params};
    map.insert(pt(0.5, 0.5, 0.5), vec(0, 0, -1));
    map.insert(pt(0.5, 0.5, 0.5), vec(0, 0, -1));

    EXPECT_FALSE(map.nearest(ptf(0.5, 0.5, 0.5), 0.1f).has_value()) << "seen twice, three are needed";
    EXPECT_TRUE(map.toPointCloud().points.empty());
    EXPECT_EQ(map.size(), 1u) << "but it is in the map";

    map.insert(pt(0.5, 0.5, 0.5), vec(0, 0, -1));

    EXPECT_TRUE(map.nearest(ptf(0.5, 0.5, 0.5), 0.1f).has_value());
    EXPECT_EQ(map.toPointCloud().points.size(), 1u);
}

TEST(VoxelMapTest, DisagreeingNormalsMakeAVoxelUnreliable)
{
    VoxelMap map{trusting(0.1)};
    map.insert(pt(0.05, 0.05, 0.05), vec(0, 0, -1));
    map.insert(pt(0.06, 0.05, 0.05), vec(0, 0, 1));   // the other way round: the mean normal is zero

    ASSERT_NE(map.find(pt(0.05, 0.05, 0.05)), nullptr);
    EXPECT_FALSE(map.isReliable(*map.find(pt(0.05, 0.05, 0.05))));
    EXPECT_FALSE(map.nearest(ptf(0.05, 0.05, 0.05), 0.1f).has_value());
}

TEST(VoxelMapTest, SlightlyDifferentNormalsAreAveragedAndStayReliable)
{
    VoxelMap map{trusting(0.1)};
    const double tilt = 0.1;   // radians
    map.insert(pt(0.05, 0.05, 0.05), vec(std::sin(tilt), 0, -std::cos(tilt)));
    map.insert(pt(0.05, 0.05, 0.05), vec(-std::sin(tilt), 0, -std::cos(tilt)));

    const auto found = map.nearest(ptf(0.05, 0.05, 0.05), 0.1f);

    ASSERT_TRUE(found.has_value());
    EXPECT_NEAR(found->normal[0], 0.f, 1e-6f);
    EXPECT_NEAR(found->normal[2], -1.f, 1e-6f) << "the normal handed out is a unit vector, not the shortened mean";
}

TEST(VoxelMapTest, NormalOfAnyLengthIsNormalised)
{
    VoxelMap map{trusting()};
    map.insert(pt(0.5, 0.5, 0.5), vec(0, 0, -7.0));

    const auto found = map.nearest(ptf(0.5, 0.5, 0.5), 0.1f);

    ASSERT_TRUE(found.has_value());
    EXPECT_NEAR(found->normal[2], -1.f, 1e-6f);
}

TEST(VoxelMapTest, PointsWithoutAUsableNormalOrPositionAreNotInserted)
{
    VoxelMap map{trusting()};
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();

    EXPECT_FALSE(map.insert(pt(0.5, 0.5, 0.5), vec(0, 0, 0)));
    EXPECT_FALSE(map.insert(pt(0.5, 0.5, 0.5), vec(nan, 0, 0)));
    EXPECT_FALSE(map.insert(pt(nan, 0.5, 0.5), vec(0, 0, -1)));
    EXPECT_FALSE(map.insert(pt(1e15, 0.5, 0.5), vec(0, 0, -1)));
    EXPECT_FALSE(map.insert(pt(std::numeric_limits<double>::infinity(), 0.5, 0.5), vec(0, 0, -1)));
    EXPECT_TRUE(map.empty());
}

TEST(VoxelMapTest, NearestIsTheClosestOfSeveralVoxels)
{
    VoxelMap map{trusting()};
    map.insert(pt(0.30, 0.0, 1.0), vec(0, 0, -1));
    map.insert(pt(0.36, 0.0, 1.0), vec(0, 0, -1));
    map.insert(pt(0.50, 0.0, 1.0), vec(0, 0, -1));

    const auto found = map.nearest(ptf(0.40, 0.0, 1.0), 0.5f);

    ASSERT_TRUE(found.has_value());
    EXPECT_NEAR(found->point[0], 0.36f, 1e-6f);
    EXPECT_NEAR(found->distance, 0.04f, 1e-6f);
}

TEST(VoxelMapTest, NearestLooksIntoTheNeighbouringVoxelsAndFartherOnes)
{
    VoxelMap map{trusting(0.02)};
    map.insert(pt(0.100, 0.0, 1.0), vec(0, 0, -1));

    // a few voxels away, outside of every voxel which touches the query's
    const auto near = map.nearest(ptf(0.160, 0.0, 1.0), 0.1f);
    ASSERT_TRUE(near.has_value());
    EXPECT_NEAR(near->distance, 0.06f, 1e-5f);
    // ... but not when the maximum distance is smaller
    EXPECT_FALSE(map.nearest(ptf(0.160, 0.0, 1.0), 0.05f).has_value());
    // ... or when the point lies on the other side of zero
    const auto across = map.nearest(ptf(-0.02, 0.0, 1.0), 0.15f);
    ASSERT_TRUE(across.has_value());
    EXPECT_NEAR(across->distance, 0.12f, 1e-5f);
}

TEST(VoxelMapTest, NearestMatchesAnExhaustiveSearch)
{
    VoxelMap map{trusting(0.03)};
    std::mt19937 generator{7u};
    std::uniform_real_distribution<double> coordinate{-0.5, 0.5};
    PointCloudWithNormals reference;
    for (int i = 0; i < 400; ++i)
    {
        const auto p = pt(coordinate(generator), coordinate(generator), coordinate(generator));
        map.insert(p, vec(0, 0, -1));
    }
    const auto cloud = map.toPointCloud();   // the means of the voxels: what the search compares with

    for (int i = 0; i < 100; ++i)
    {
        const auto query = ptf(coordinate(generator), coordinate(generator), coordinate(generator));
        double bestSquared = 0.2 * 0.2;
        bool any = false;
        for (const auto& p : cloud.points)
        {
            const double d = (p[0] - query[0]) * (p[0] - query[0]) + (p[1] - query[1]) * (p[1] - query[1])
                             + (p[2] - query[2]) * (p[2] - query[2]);
            if (d <= bestSquared) { bestSquared = d; any = true; }
        }

        const auto found = map.nearest(query, 0.2f);

        ASSERT_EQ(found.has_value(), any) << "query " << i;
        if (any)
        {
            EXPECT_NEAR(found->distance, std::sqrt(bestSquared), 1e-5) << "query " << i;
        }
    }
}

TEST(VoxelMapTest, ZeroMaximumDistanceFindsOnlyAnExactHit)
{
    VoxelMap map{trusting()};
    map.insert(pt(0.5, 0.5, 0.5), vec(0, 0, -1));

    EXPECT_TRUE(map.nearest(ptf(0.5, 0.5, 0.5), 0.f).has_value());
    EXPECT_FALSE(map.nearest(ptf(0.501, 0.5, 0.5), 0.f).has_value());
    EXPECT_FALSE(map.nearest(ptf(0.5, 0.5, 0.5), -1.f).has_value());
}

TEST(VoxelMapTest, MeanFollowsNewDataOnceTheCountIsCapped)
{
    VoxelMapParams params;
    params.voxelSize = 0.1;
    params.maxCount = 4;
    params.minCount = 1;
    VoxelMap map{params};
    for (int i = 0; i < 100; ++i) { map.insert(pt(0.010, 0.05, 0.05), vec(0, 0, -1)); }
    for (int i = 0; i < 100; ++i) { map.insert(pt(0.090, 0.05, 0.05), vec(0, 0, -1)); }

    const auto* voxel = map.find(pt(0.05, 0.05, 0.05));

    ASSERT_NE(voxel, nullptr);
    EXPECT_EQ(voxel->count, 4u) << "the count does not grow past the maximum";
    EXPECT_NEAR(voxel->mean[0], 0.090, 1e-4) << "the old observations have faded";
}

TEST(VoxelMapTest, WholeScanIsMovedByThePoseAndItsNormalsAreTurned)
{
    PointCloudWithNormals scan;
    scan.points = {ptf(0.0, 0.0, 1.0), ptf(0.1, 0.0, 1.0), ptf(0.2, 0.0, 1.0)};
    scan.normals = {ptf(0.0, 0.0, -1.0), ptf(0.0, 0.0, -1.0), ptf(0.0, 0.0, 0.0)};   // the last one has none
    // the sensor is at x = 2 and turned by 90 degrees about y: its forward axis (z) points along +x
    const auto pose = Transform3D<double>::fromTranslation(vec(2.0, 0.0, 0.0))
                      * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), M_PI / 2.0);
    VoxelMap map{trusting(0.05)};

    const auto added = map.insert(scan, pose);

    EXPECT_EQ(added, 2u);
    EXPECT_EQ(map.size(), 2u);
    const auto found = map.nearest(ptf(3.0, 0.0, 0.0), 0.02f);   // the point (0, 0, 1) of the scan: 1 m ahead of the sensor
    ASSERT_TRUE(found.has_value());
    EXPECT_NEAR(found->point[0], 3.0f, 1e-5f);
    EXPECT_NEAR(found->point[2], 0.0f, 1e-5f);
    EXPECT_NEAR(found->normal[0], -1.f, 1e-5f) << "the normal of a wall which faces the sensor, in the map: back along x";
    EXPECT_NEAR(found->normal[2], 0.f, 1e-5f);
}

TEST(VoxelMapTest, ScanWithFewerNormalsThanPointsOnlyUsesThePairs)
{
    PointCloudWithNormals scan;
    scan.points = {ptf(0.0, 0.0, 1.0), ptf(0.1, 0.0, 1.0), ptf(0.2, 0.0, 1.0)};
    scan.normals = {ptf(0.0, 0.0, -1.0)};
    VoxelMap map{trusting()};

    EXPECT_EQ(map.insert(scan, Transform3D<double>{}), 1u);
}

TEST(VoxelMapTest, SeeingASurfaceAgainAveragesTheNoiseAway)
{
    // a wall seen 60 times with a noise of 9 mm along the ray, as the sensor does; it lies in the middle of a
    // layer of voxels (z from 1.0 to 1.05), see SurfaceOnAVoxelBoundaryIsSplitBetweenTwoVoxels for the other case
    constexpr double wall = 1.025;
    VoxelMapParams params;
    params.voxelSize = 0.05;
    VoxelMap map{params};
    std::mt19937 generator{3u};
    std::normal_distribution<double> noise{0.0, 0.009};
    for (int scan = 0; scan < 60; ++scan)
    {
        for (double x = 0.0; x < 0.5; x += 0.015)
        {
            for (double y = 0.0; y < 0.5; y += 0.015)
            {
                map.insert(pt(x, y, wall + noise(generator)), vec(0, 0, -1));
            }
        }
    }

    const auto cloud = map.toPointCloud();

    ASSERT_GT(cloud.points.size(), 50u);
    EXPECT_LT(cloud.points.size(), 115u) << "the wall covers 100 voxels; the stray points of the noise tail, which land in the layer "
                                            "next to it, do not make voxels of their own";
    double sumSquares = 0.0;
    for (const auto& p : cloud.points) { sumSquares += (p[2] - wall) * (p[2] - wall); }
    const double rms = std::sqrt(sumSquares / static_cast<double>(cloud.points.size()));
    EXPECT_LT(rms, 0.003) << "the mean of the voxels is much flatter than a single scan (9 mm)";
}

TEST(VoxelMapTest, SurfaceOnAVoxelBoundaryIsSplitBetweenTwoVoxels)
{
    // The limit of a map of voxel means, worth knowing: a surface which lies within the noise of the boundary
    // between two layers of voxels is split in two, and each half is the tail of the noise, so the two means
    // are pulled apart (by about 0.8 of the noise each) however often the surface is seen.
    VoxelMapParams params;
    params.voxelSize = 0.05;
    VoxelMap map{params};
    std::mt19937 generator{3u};
    std::normal_distribution<double> noise{0.0, 0.009};
    for (int scan = 0; scan < 60; ++scan)
    {
        for (double x = 0.0; x < 0.5; x += 0.015)
        {
            for (double y = 0.0; y < 0.5; y += 0.015)
            {
                map.insert(pt(x, y, 1.0 + noise(generator)), vec(0, 0, -1));   // z = 1.0 is a boundary
            }
        }
    }

    const auto* below = map.find(pt(0.025, 0.025, 0.99));
    const auto* above = map.find(pt(0.025, 0.025, 1.01));

    ASSERT_NE(below, nullptr);
    ASSERT_NE(above, nullptr);
    EXPECT_LT(below->mean[2], 1.0 - 0.004);
    EXPECT_GT(above->mean[2], 1.0 + 0.004);
}

TEST(VoxelMapTest, StrayVoxelNextToAWellObservedSurfaceIsAShadow)
{
    VoxelMapParams params;
    params.voxelSize = 0.05;
    params.minCount = 3;
    VoxelMap map{params};
    for (int i = 0; i < 40; ++i) { map.insert(pt(0.025, 0.025, 1.025), vec(0, 0, -1)); }   // the surface
    for (int i = 0; i < 5; ++i) { map.insert(pt(0.025, 0.025, 1.060), vec(0, 0, -1)); }    // stray points one layer behind it

    ASSERT_NE(map.find(pt(0.025, 0.025, 1.06)), nullptr);
    EXPECT_FALSE(map.isReliable(*map.find(pt(0.025, 0.025, 1.06)))) << "a shadow: its neighbour has 8 times more";
    EXPECT_TRUE(map.isReliable(*map.find(pt(0.025, 0.025, 1.025))));
    EXPECT_EQ(map.toPointCloud().points.size(), 1u);
}

TEST(VoxelMapTest, ShadowTestCanBeTurnedOff)
{
    VoxelMapParams params;
    params.voxelSize = 0.05;
    params.shadowRatio = 0.0;
    VoxelMap map{params};
    for (int i = 0; i < 40; ++i) { map.insert(pt(0.025, 0.025, 1.025), vec(0, 0, -1)); }
    for (int i = 0; i < 5; ++i) { map.insert(pt(0.025, 0.025, 1.060), vec(0, 0, -1)); }

    EXPECT_EQ(map.toPointCloud().points.size(), 2u);
}

TEST(VoxelMapTest, TwoWellObservedLayersAreBothKept)
{
    VoxelMapParams params;
    params.voxelSize = 0.05;
    VoxelMap map{params};
    for (int i = 0; i < 30; ++i) { map.insert(pt(0.025, 0.025, 1.040), vec(0, 0, -1)); }
    for (int i = 0; i < 25; ++i) { map.insert(pt(0.025, 0.025, 1.060), vec(0, 0, -1)); }   // similar counts: a split surface

    EXPECT_EQ(map.toPointCloud().points.size(), 2u);
}

TEST(VoxelMapTest, NeighbourWithADifferentNormalDoesNotMakeAShadow)
{
    VoxelMapParams params;
    params.voxelSize = 0.05;
    VoxelMap map{params};
    for (int i = 0; i < 40; ++i) { map.insert(pt(0.025, 0.025, 1.025), vec(0, 0, -1)); }
    for (int i = 0; i < 5; ++i) { map.insert(pt(0.025, 0.025, 1.060), vec(0, -1, 0)); }   // another surface

    EXPECT_EQ(map.toPointCloud().points.size(), 2u);
}

TEST(VoxelMapTest, ToPointCloudHasUnitNormalsInTheSameOrder)
{
    VoxelMap map{trusting(0.1)};
    map.insert(pt(0.05, 0.05, 0.05), vec(0, 0, -3));
    map.insert(pt(0.55, 0.05, 0.05), vec(1, 0, 0));

    const auto cloud = map.toPointCloud();

    ASSERT_EQ(cloud.points.size(), 2u);
    ASSERT_EQ(cloud.normals.size(), 2u);
    for (size_t i = 0; i < 2; ++i)
    {
        const double length = std::sqrt(cloud.normals[i][0] * cloud.normals[i][0] + cloud.normals[i][1] * cloud.normals[i][1]
                                        + cloud.normals[i][2] * cloud.normals[i][2]);
        EXPECT_NEAR(length, 1.0, 1e-6);
    }
}

TEST(VoxelMapTest, ClearEmptiesTheMap)
{
    VoxelMap map{trusting()};
    map.insert(pt(0.5, 0.5, 0.5), vec(0, 0, -1));

    map.clear();

    EXPECT_TRUE(map.empty());
    EXPECT_FALSE(map.nearest(ptf(0.5, 0.5, 0.5), 1.f).has_value());
}

TEST(VoxelMapTest, ManyPointsAreAllFound)
{
    VoxelMap map{trusting(0.01)};
    std::mt19937 generator{11u};
    std::uniform_real_distribution<double> coordinate{-3.0, 3.0};
    std::vector<Point3D<double>> points;
    for (int i = 0; i < 50000; ++i)
    {
        points.push_back(pt(coordinate(generator), coordinate(generator), coordinate(generator)));
        map.insert(points.back(), vec(0, 0, -1));
    }

    EXPECT_GT(map.size(), 49000u) << "50000 random points in 216 million voxels: almost all in a voxel of their own";
    for (size_t i = 0; i < points.size(); i += 101)
    {
        EXPECT_NE(map.find(points[i]), nullptr) << "point " << i;
    }
}

} // namespace lidar_viewer::tests::units
