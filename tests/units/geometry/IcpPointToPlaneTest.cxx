#include "lidar_viewer/geometry/functions/IcpPointToPlane.h"
#include "lidar_viewer/geometry/types/OctreeFromPointCloud.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/geometry/types/VoxelMap.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <optional>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::functions::icpPointToPlane;
using lidar_viewer::geometry::functions::icpPointToPlaneWithMatcher;
using lidar_viewer::geometry::functions::IcpParams;
using lidar_viewer::geometry::functions::IcpStatus;
using lidar_viewer::geometry::types::OctreeFromPointCloud;
using lidar_viewer::geometry::types::PointCloud3D;
using lidar_viewer::geometry::types::VoxelMap;
using lidar_viewer::geometry::types::VoxelMapParams;
using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::linalg::Point3D;
using lidar_viewer::linalg::Vector3D;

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

struct Scene
{
    PointCloud3D<float> points;
    PointCloud3D<float> normals;
};

constexpr double Step = 0.02;

/// a wall facing the sensor at z = 1, x in [-0.8, 0.8], y in [-0.5, 0.5]
void addFrontWall(Scene& scene)
{
    for (double x = -0.8; x <= 0.8; x += Step) { for (double y = -0.5; y <= 0.5; y += Step)
    {
        scene.points.push_back(point(x, y, 1.0));
        scene.normals.push_back(point(0.0, 0.0, -1.0));
    } }
}

/// a wall at x = 0.6 coming towards the sensor, z in [0.3, 1], y in [-0.5, 0.5]
void addSideWall(Scene& scene)
{
    for (double z = 0.3; z <= 1.0; z += Step) { for (double y = -0.5; y <= 0.5; y += Step)
    {
        scene.points.push_back(point(0.6, y, z));
        scene.normals.push_back(point(-1.0, 0.0, 0.0));
    } }
}

/// a floor at y = -0.4, x in [-0.8, 0.6], z in [0.3, 1]
void addFloor(Scene& scene)
{
    for (double x = -0.8; x <= 0.6; x += Step) { for (double z = 0.3; z <= 1.0; z += Step)
    {
        scene.points.push_back(point(x, -0.4, z));
        scene.normals.push_back(point(0.0, 1.0, 0.0));
    } }
}

/// what a sensor sees which moved by `pose` (its pose in the frame of the scene): the scene in the
/// frame of the sensor, points and normals
Scene seenFrom(const Scene& scene, const Transform3D<double>& pose)
{
    const auto inverse = pose.inverse();
    Scene result;
    for (size_t i = 0; i < scene.points.size(); ++i)
    {
        result.points.push_back(Point3D<float>{inverse(Point3D<double>{scene.points[i]})});
        const auto n = inverse.rotate(Vector3D<double>{std::array<double, 3>{scene.normals[i][0], scene.normals[i][1], scene.normals[i][2]}});
        result.normals.push_back(point(n[0], n[1], n[2]));
    }
    return result;
}

Transform3D<double> motion()
{
    return Transform3D<double>::fromTranslation(vec(0.04, 0.02, 0.03))
           * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), 3.0 * M_PI / 180.0);
}

} // namespace

TEST(IcpPointToPlaneTest, RecoversTheMotionOfACornerWithAFloor)
{
    Scene scene;
    addFrontWall(scene);
    addSideWall(scene);
    addFloor(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto source = seenFrom(scene, motion());

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals);

    EXPECT_TRUE(result.status == IcpStatus::Converged || result.status == IcpStatus::MaxIterations);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        EXPECT_NEAR(result.transform.translation()[axis], motion().translation()[axis], 2e-3) << "axis " << axis;
    }
    const auto residual = result.transform * motion().inverse();   // what is left of the rotation
    EXPECT_NEAR(residual.rotation()(0, 2), 0.0, 2e-3);
    EXPECT_NEAR(residual.rotation()(2, 0), 0.0, 2e-3);
    EXPECT_LT(result.rmse, 2e-3);
    EXPECT_EQ(result.constrainedDimensions, 6u);
}

TEST(IcpPointToPlaneTest, VerticalWallsLeaveTheVerticalMotionAtZero)
{
    Scene scene;
    addFrontWall(scene);
    addSideWall(scene);   // no floor: nothing says how high the sensor is
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto source = seenFrom(scene, motion());   // moved up by 0.02, too

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals);

    EXPECT_EQ(result.constrainedDimensions, 5u);
    EXPECT_NEAR(result.transform.translation()[1], 0.0, 1e-3) << "the undetermined direction is not made up";
    EXPECT_NEAR(result.transform.translation()[0], 0.04, 3e-3);
    EXPECT_NEAR(result.transform.translation()[2], 0.03, 3e-3);
    EXPECT_LT(result.rmse, 2e-3);
}

TEST(IcpPointToPlaneTest, SlidingAlongASingleWallIsNotInvented)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto slid = Transform3D<double>::fromTranslation(vec(0.1, 0.05, 0.0));   // along the wall
    const auto source = seenFrom(scene, slid);

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals);

    EXPECT_EQ(result.constrainedDimensions, 3u) << "a plane fixes the distance to it and two rotations";
    EXPECT_NEAR(result.transform.translation()[0], 0.0, 1e-6);
    EXPECT_NEAR(result.transform.translation()[1], 0.0, 1e-6);
    EXPECT_LT(result.rmse, 1e-3);
}

TEST(IcpPointToPlaneTest, WallMovedTowardsItIsFound)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto source = seenFrom(scene, Transform3D<double>::fromTranslation(vec(0.0, 0.0, 0.05)));

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals);

    EXPECT_NEAR(result.transform.translation()[2], 0.05, 1e-3);
}

TEST(IcpPointToPlaneTest, IdenticalCloudsGiveTheIdentity)
{
    Scene scene;
    addFrontWall(scene);
    addSideWall(scene);
    addFloor(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};

    const auto result = icpPointToPlane(scene.points, scene.normals, target, scene.normals);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    EXPECT_LT(linalg::norm(result.transform.translation()), 1e-6);
    EXPECT_LT(result.rmse, 1e-6);
}

TEST(IcpPointToPlaneTest, PairsWhoseNormalsDisagreeAreNotUsed)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    auto source = scene;
    for (auto& normal : source.normals) { normal = point(1.0, 0.0, 0.0); }   // turned by 90 degrees

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences);
    EXPECT_EQ(result.inliers, 0u);
    EXPECT_EQ(result.iterations, 0u);
}

TEST(IcpPointToPlaneTest, PointsWithoutNormalsAreSkipped)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    auto source = scene;
    for (auto& normal : source.normals) { normal = point(0.0, 0.0, 0.0); }

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences);
}

TEST(IcpPointToPlaneTest, MismatchedNormalCountsAreRejectedWithoutCrashing)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    PointCloud3D<float> tooFew(scene.points.size() / 2, point(0.0, 0.0, -1.0));

    EXPECT_EQ(icpPointToPlane(scene.points, tooFew, target, scene.normals).status, IcpStatus::TooFewCorrespondences);
    EXPECT_EQ(icpPointToPlane(scene.points, scene.normals, target, tooFew).status, IcpStatus::TooFewCorrespondences);
}

TEST(IcpPointToPlaneTest, InitialGuessIsKeptWhenNothingCanBeDone)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    auto source = scene;
    for (auto& normal : source.normals) { normal = point(0.0, 0.0, 0.0); }
    const auto guess = Transform3D<double>::fromTranslation(vec(0.01, 0.02, 0.03));

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals, guess);

    EXPECT_NEAR(result.transform.translation()[0], 0.01, 1e-12);
    EXPECT_NEAR(result.transform.translation()[2], 0.03, 1e-12);
}

TEST(IcpPointToPlaneTest, MatchingDistanceLimitsWhatIsFound)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto source = seenFrom(scene, Transform3D<double>::fromTranslation(vec(0.0, 0.0, 0.5)));   // 0.5 m away
    IcpParams params;
    params.maxCorrespondenceDistance = 0.1;

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals, {}, params);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences) << "the wall is farther than the matching distance";
}

TEST(IcpPointToPlaneTest, WorksAgainstAVoxelMap)
{
    Scene scene;
    addFrontWall(scene);
    addSideWall(scene);
    addFloor(scene);
    VoxelMapParams params;
    params.voxelSize = 0.02;
    params.minCount = 1;
    VoxelMap map{params};
    for (size_t i = 0; i < scene.points.size(); ++i)
    {
        map.insert(Point3D<double>{scene.points[i]}, vec(scene.normals[i][0], scene.normals[i][1], scene.normals[i][2]));
    }
    const auto source = seenFrom(scene, motion());

    const auto result = icpPointToPlaneWithMatcher(source.points, source.normals,
                                                   [&map](const Point3D<float>& query, const float maxDistance) { return map.nearest(query, maxDistance); });

    EXPECT_TRUE(result.status == IcpStatus::Converged || result.status == IcpStatus::MaxIterations);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        EXPECT_NEAR(result.transform.translation()[axis], motion().translation()[axis], 3e-3) << "axis " << axis;
    }
    EXPECT_EQ(result.constrainedDimensions, 6u);
}

TEST(IcpPointToPlaneTest, MatcherWhichFindsNothingGivesTooFewCorrespondences)
{
    Scene scene;
    addFrontWall(scene);
    struct Nothing { Point3D<float> point; Point3D<float> normal; };
    const auto matcher = [](const Point3D<float>&, const float) { return std::optional<Nothing>{}; };

    const auto result = icpPointToPlaneWithMatcher(scene.points, scene.normals, matcher);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences);
    EXPECT_EQ(result.inliers, 0u);
}

TEST(IcpPointToPlaneTest, MatcherCanBeAnyCallableWithAPointAndANormal)
{
    // the target is the plane z = 1: its nearest point is the foot of the perpendicular from the query
    Scene scene;
    addFrontWall(scene);
    struct Foot { Point3D<float> point; Point3D<float> normal; };
    const auto matcher = [](const Point3D<float>& query, const float maxDistance) -> std::optional<Foot>
    {
        if (std::abs(query[2] - 1.f) > maxDistance) { return std::nullopt; }
        return Foot{point(query[0], query[1], 1.0), point(0.0, 0.0, -1.0)};
    };
    const auto source = seenFrom(scene, Transform3D<double>::fromTranslation(vec(0.0, 0.0, 0.04)));

    const auto result = icpPointToPlaneWithMatcher(source.points, source.normals, matcher);

    EXPECT_NEAR(result.transform.translation()[2], 0.04, 1e-4);
    EXPECT_EQ(result.constrainedDimensions, 3u);
}

TEST(IcpPointToPlaneTest, PlanarMotionIsOffByDefault)
{
    EXPECT_FALSE(IcpParams{}.planarMotion);
}

TEST(IcpPointToPlaneTest, PlanarMotionFindsTheTurnAndTheShiftInThePlane)
{
    Scene scene;
    addFrontWall(scene);
    addSideWall(scene);
    addFloor(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto planar = Transform3D<double>::fromTranslation(vec(0.04, 0.0, 0.03))
                        * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), 3.0 * M_PI / 180.0);
    const auto source = seenFrom(scene, planar);
    IcpParams params;
    params.planarMotion = true;

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals, {}, params);

    EXPECT_NEAR(result.transform.translation()[0], 0.04, 2e-3);
    EXPECT_NEAR(result.transform.translation()[2], 0.03, 2e-3);
    EXPECT_EQ(result.transform.translation()[1], 0.0) << "no vertical motion";
    const auto residual = result.transform * planar.inverse();
    EXPECT_NEAR(residual.rotation()(2, 0), 0.0, 2e-3) << "the yaw is found";
    EXPECT_LE(result.constrainedDimensions, 3u);
    EXPECT_LT(result.rmse, 2e-3);
}

TEST(IcpPointToPlaneTest, PlanarMotionLeavesTheOtherDirectionsAtTheInitialGuess)
{
    Scene scene;
    addFrontWall(scene);
    addSideWall(scene);
    addFloor(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    // the real motion tilts and lifts the sensor, which the planar estimate must not follow
    const auto tilted = seenFrom(scene, Transform3D<double>::fromAxisAngle(vec(1.0, 0.0, 0.0), 2.0 * M_PI / 180.0)
                                        * Transform3D<double>::fromTranslation(vec(0.0, 0.03, 0.0)));
    IcpParams params;
    params.planarMotion = true;

    const auto result = icpPointToPlane(tilted.points, tilted.normals, target, scene.normals, {}, params);

    EXPECT_EQ(result.transform.translation()[1], 0.0);
    EXPECT_NEAR(result.transform.rotation()(1, 2), 0.0, 1e-12) << "no pitch";
    EXPECT_NEAR(result.transform.rotation()(2, 1), 0.0, 1e-12);
    EXPECT_NEAR(result.transform.rotation()(0, 1), 0.0, 1e-12) << "no roll";
}

TEST(IcpPointToPlaneTest, PlanarMotionKeepsTheTiltOfTheInitialGuess)
{
    Scene scene;
    addFrontWall(scene);
    addSideWall(scene);
    addFloor(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto guess = Transform3D<double>::fromAxisAngle(vec(1.0, 0.0, 0.0), 1.0 * M_PI / 180.0);   // a small pitch
    const auto source = seenFrom(scene, guess * Transform3D<double>::fromTranslation(vec(0.02, 0.0, 0.0)));
    IcpParams params;
    params.planarMotion = true;

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals, guess, params);

    EXPECT_NEAR(result.transform.rotation()(2, 1), guess.rotation()(2, 1), 1e-9) << "the pitch is the one of the guess";
    EXPECT_NEAR(result.transform.translation()[1], guess.translation()[1], 1e-12);
}

TEST(IcpPointToPlaneTest, PlanarMotionOnASingleWallDeterminesTheDistanceAndTheTurn)
{
    Scene scene;
    addFrontWall(scene);
    OctreeFromPointCloud<Point3D<float>> target{scene.points, 32};
    const auto source = seenFrom(scene, Transform3D<double>::fromTranslation(vec(0.0, 0.0, 0.03)));
    IcpParams params;
    params.planarMotion = true;

    const auto result = icpPointToPlane(source.points, source.normals, target, scene.normals, {}, params);

    EXPECT_EQ(result.constrainedDimensions, 2u) << "the distance to the wall and the turn; the shift along it is free";
    EXPECT_NEAR(result.transform.translation()[2], 0.03, 1e-3);
}

} // namespace lidar_viewer::tests::units
