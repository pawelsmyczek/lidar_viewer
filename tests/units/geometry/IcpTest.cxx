#include "lidar_viewer/geometry/functions/Icp.h"
#include "lidar_viewer/geometry/functions/TransformPointCloud.h"
#include "lidar_viewer/geometry/types/OctreeFromPointCloud.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::functions::icp;
using lidar_viewer::geometry::functions::IcpParams;
using lidar_viewer::geometry::functions::IcpStatus;
using lidar_viewer::geometry::functions::transformPointCloud;
using lidar_viewer::geometry::types::OctreeFromPointCloud;
using lidar_viewer::geometry::types::PointCloud3D;
using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::linalg::Point3D;
using lidar_viewer::linalg::Vector3D;

namespace
{

template <typename T = double>
Point3D<T> point(T x, T y, T z)
{
    return Point3D<T>{std::array<T, 3>{x, y, z}};
}

Vector3D<double> vec(double x, double y, double z)
{
    return Vector3D<double>{std::array<double, 3>{x, y, z}};
}

template <typename T = double>
PointCloud3D<T> randomCloud(const size_t size, const double extent, const unsigned seed)
{
    std::mt19937 generator{seed};
    std::uniform_real_distribution<double> coordinate{-extent, extent};
    PointCloud3D<T> cloud;
    for (size_t i = 0; i < size; ++i)
    {
        cloud.push_back(point<T>(static_cast<T>(coordinate(generator)), static_cast<T>(coordinate(generator)),
                                 static_cast<T>(coordinate(generator))));
    }
    return cloud;
}

Transform3D<double> pose(const double roll, const double pitch, const double yaw, const Vector3D<double>& translation)
{
    return Transform3D<double>::fromTranslation(translation) * Transform3D<double>::fromRollPitchYaw(roll, pitch, yaw);
}

/// a small pose: well within the range where the nearest neighbours of a 2000 point cloud are right
Transform3D<double> smallPose()
{
    return pose(0.02, -0.015, 0.03, vec(0.03, -0.02, 0.01));
}

void expectTransformNear(const Transform3D<double>& actual, const Transform3D<double>& expected, const double tolerance)
{
    for (size_t row = 0; row < 3; ++row)
    {
        for (size_t col = 0; col < 3; ++col)
        {
            EXPECT_NEAR(actual.rotation()(col, row), expected.rotation()(col, row), tolerance)
                << "rotation row " << row << ", col " << col;
        }
    }
    for (size_t i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(actual.translation()[i], expected.translation()[i], tolerance) << "translation " << i;
    }
}

/// the target cloud, and the source cloud which `truth` maps onto it
struct Scene
{
    PointCloud3D<double> target;
    PointCloud3D<double> source;
};

Scene makeScene(const Transform3D<double>& truth, const size_t size = 2000, const unsigned seed = 1u)
{
    Scene scene;
    scene.target = randomCloud(size, 1.0, seed);
    scene.source = transformPointCloud(scene.target, truth.inverse());
    return scene;
}

using Tree = OctreeFromPointCloud<Point3D<double>>;

} // namespace

TEST(IcpTest, RecoversASmallPoseExactly)
{
    const auto truth = smallPose();
    const auto scene = makeScene(truth);
    const Tree tree{scene.target, 32};

    const auto result = icp(scene.source, tree);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    expectTransformNear(result.transform, truth, 1e-8);
    EXPECT_LT(result.rmse, 1e-8);
    EXPECT_EQ(result.inliers, scene.source.size());
    EXPECT_TRUE(result.transform.isRotation(1e-9));
}

TEST(IcpTest, IdenticalCloudsGiveTheIdentityAtOnce)
{
    const auto cloud = randomCloud(500, 1.0, 2u);
    const Tree tree{cloud, 32};

    const auto result = icp(cloud, tree);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    EXPECT_LE(result.iterations, 2u);
    expectTransformNear(result.transform, Transform3D<double>::identity(), 1e-12);
    EXPECT_NEAR(result.rmse, 0.0, 1e-12);
}

TEST(IcpTest, AnExactInitialGuessConvergesImmediately)
{
    const auto truth = smallPose();
    const auto scene = makeScene(truth);
    const Tree tree{scene.target, 32};

    const auto result = icp(scene.source, tree, truth);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    EXPECT_LE(result.iterations, 2u);
    expectTransformNear(result.transform, truth, 1e-9);
}

TEST(IcpTest, ALargePoseIsRecoveredFromAGuessInItsNeighbourhood)
{
    const auto truth = pose(0.3, -0.25, 0.4, vec(0.3, -0.2, 0.25));
    const auto scene = makeScene(truth);
    const Tree tree{scene.target, 32};
    const auto guess = pose(0.03, 0.0, -0.02, vec(0.02, 0.03, -0.02)) * truth;   // a bit off the truth

    IcpParams params;
    params.maxIterations = 60;
    const auto result = icp(scene.source, tree, guess, params);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    expectTransformNear(result.transform, truth, 1e-6);
}

TEST(IcpTest, ANoisyTargetGivesAnEstimateCloseToTheTruth)
{
    const auto truth = smallPose();
    auto scene = makeScene(truth);
    std::mt19937 generator{77};
    std::normal_distribution<double> noise{0.0, 0.002};
    for (auto& p : scene.target)
    {
        p = point(p[0] + noise(generator), p[1] + noise(generator), p[2] + noise(generator));
    }
    const Tree tree{scene.target, 32};

    const auto result = icp(scene.source, tree);

    EXPECT_NE(result.status, IcpStatus::TooFewCorrespondences);
    expectTransformNear(result.transform, truth, 0.01);
    EXPECT_NEAR(result.rmse, 0.002 * std::sqrt(3.0), 0.002);
}

TEST(IcpTest, OutliersFarFromTheTargetAreRejected)
{
    const auto truth = smallPose();
    auto scene = makeScene(truth);
    const auto outliers = randomCloud(300, 8.0, 5u);   // spread far around the cloud, most of them outside of it
    size_t farOutliers = 0;
    for (const auto& p : outliers)
    {
        if (std::abs(p[0]) > 3.0 || std::abs(p[1]) > 3.0 || std::abs(p[2]) > 3.0)
        {
            scene.source.push_back(p);
            ++farOutliers;
        }
    }
    ASSERT_GT(farOutliers, 100u);
    const Tree tree{scene.target, 32};

    IcpParams params;
    params.maxCorrespondenceDistance = 0.3;
    const auto result = icp(scene.source, tree, {}, params);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    expectTransformNear(result.transform, truth, 1e-7);
    EXPECT_EQ(result.inliers, scene.source.size() - farOutliers);   // exactly the real points were matched
}

TEST(IcpTest, SourceCoveringOnlyPartOfTheTargetIsAligned)
{
    const auto truth = smallPose();
    const auto scene = makeScene(truth);
    PointCloud3D<double> halfOfTheSource;
    for (const auto& p : scene.source)
    {
        if (p[0] > 0.0)
        {
            halfOfTheSource.push_back(p);
        }
    }
    ASSERT_GT(halfOfTheSource.size(), 500u);
    const Tree tree{scene.target, 32};

    const auto result = icp(halfOfTheSource, tree);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    expectTransformNear(result.transform, truth, 1e-6);
    EXPECT_EQ(result.inliers, halfOfTheSource.size());
}

TEST(IcpTest, ALargeInitialMatchingDistanceStillConverges)
{
    const auto truth = smallPose();
    const auto scene = makeScene(truth);
    const Tree tree{scene.target, 32};

    IcpParams params;
    params.maxCorrespondenceDistance = 10.0;   // every point is matched in the first iteration
    const auto result = icp(scene.source, tree, {}, params);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    expectTransformNear(result.transform, truth, 1e-6);
}

TEST(IcpTest, CloudsTooFarApartFindTooFewCorrespondences)
{
    const auto scene = makeScene(Transform3D<double>::fromTranslation(vec(100.0, 0.0, 0.0)));
    const Tree tree{scene.target, 32};
    const auto guess = smallPose();

    const auto result = icp(scene.source, tree, guess);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences);
    EXPECT_EQ(result.iterations, 0u);
    EXPECT_EQ(result.inliers, 0u);
    EXPECT_TRUE(std::isinf(result.rmse));
    expectTransformNear(result.transform, guess, 0.0);   // the initial guess is returned untouched
}

TEST(IcpTest, MinimumNumberOfCorrespondencesIsRespected)
{
    const auto scene = makeScene(smallPose(), 100);
    const Tree tree{scene.target, 32};

    IcpParams params;
    params.minCorrespondences = 101;
    const auto result = icp(scene.source, tree, {}, params);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences);
    EXPECT_EQ(result.inliers, 100u);
}

TEST(IcpTest, AnEmptySourceFindsTooFewCorrespondences)
{
    const auto target = randomCloud(100, 1.0, 6u);
    const Tree tree{target, 32};
    const auto guess = smallPose();

    const auto result = icp(PointCloud3D<double>{}, tree, guess);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences);
    EXPECT_EQ(result.inliers, 0u);
    expectTransformNear(result.transform, guess, 0.0);
}

TEST(IcpTest, AnEmptyTargetFindsTooFewCorrespondences)
{
    const PointCloud3D<double> emptyTarget;
    const Tree tree{emptyTarget, 32};
    const auto source = randomCloud(100, 1.0, 8u);
    const auto guess = smallPose();

    const auto result = icp(source, tree, guess);

    EXPECT_EQ(result.status, IcpStatus::TooFewCorrespondences);
    EXPECT_EQ(result.inliers, 0u);
    expectTransformNear(result.transform, guess, 0.0);
}

TEST(IcpTest, StopsAtTheMaximumNumberOfIterations)
{
    const auto scene = makeScene(pose(0.3, -0.25, 0.4, vec(0.3, -0.2, 0.25)));
    const Tree tree{scene.target, 32};

    IcpParams params;
    params.maxIterations = 1;
    params.maxCorrespondenceDistance = 5.0;
    const auto result = icp(scene.source, tree, {}, params);

    EXPECT_EQ(result.status, IcpStatus::MaxIterations);
    EXPECT_EQ(result.iterations, 1u);
    EXPECT_TRUE(std::isfinite(result.rmse));
}

TEST(IcpTest, ZeroIterationsReturnTheInitialGuess)
{
    const auto scene = makeScene(smallPose());
    const Tree tree{scene.target, 32};
    const auto guess = smallPose();

    IcpParams params;
    params.maxIterations = 0;
    const auto result = icp(scene.source, tree, guess, params);

    EXPECT_EQ(result.status, IcpStatus::MaxIterations);
    EXPECT_EQ(result.iterations, 0u);
    EXPECT_TRUE(std::isinf(result.rmse));
    expectTransformNear(result.transform, guess, 0.0);
}

TEST(IcpTest, PointsOnALineAreReportedAsDegenerate)
{
    PointCloud3D<double> target;
    for (int i = 0; i < 100; ++i)
    {
        target.push_back(point(0.01 * i, 0.0, 0.0));
    }
    const auto source = transformPointCloud(target, Transform3D<double>::fromTranslation(vec(0.003, 0.0, 0.0)));
    const Tree tree{target, 32};
    const auto guess = Transform3D<double>::identity();

    const auto result = icp(source, tree, guess);

    EXPECT_EQ(result.status, IcpStatus::Degenerate);
    EXPECT_EQ(result.iterations, 0u);
    expectTransformNear(result.transform, guess, 0.0);   // no step is made with an undetermined rotation
}

TEST(IcpTest, WorksForFloatCloudsWithADoublePose)
{
    const auto truth = smallPose();
    const auto target = randomCloud<float>(2000, 1.0, 7u);
    const auto source = transformPointCloud(target, truth.inverse());
    const OctreeFromPointCloud<Point3D<float>> tree{target, 32};

    const auto result = icp(source, tree);

    EXPECT_EQ(result.status, IcpStatus::Converged);
    expectTransformNear(result.transform, truth, 1e-5);
}

TEST(IcpTest, TheResultIsAlwaysAProperRotation)
{
    const auto scene = makeScene(smallPose());
    const Tree tree{scene.target, 32};

    for (const size_t iterations : {size_t{1}, size_t{2}, size_t{5}, size_t{30}})
    {
        IcpParams params;
        params.maxIterations = iterations;
        EXPECT_TRUE(icp(scene.source, tree, {}, params).transform.isRotation(1e-9)) << iterations << " iterations";
    }
}

TEST(IcpTest, MoreIterationsDoNotIncreaseTheError)
{
    const auto scene = makeScene(pose(0.15, -0.1, 0.2, vec(0.15, -0.1, 0.1)));
    const Tree tree{scene.target, 32};
    double previous = std::numeric_limits<double>::infinity();

    for (const size_t iterations : {size_t{1}, size_t{3}, size_t{8}, size_t{30}})
    {
        IcpParams params;
        params.maxIterations = iterations;
        params.maxCorrespondenceDistance = 0.6;
        params.minCorrespondenceDistance = 0.6;   // a fixed matching distance, so the errors are comparable
        const auto result = icp(scene.source, tree, {}, params);

        EXPECT_LE(result.rmse, previous + 1e-12) << iterations << " iterations";
        previous = result.rmse;
    }
}

TEST(IcpTest, DoesNotModifyTheCloudsOrTheTree)
{
    const auto scene = makeScene(smallPose(), 200);
    const Tree tree{scene.target, 32};
    const auto sourceCopy = scene.source;
    const auto targetCopy = scene.target;

    const auto result = icp(scene.source, tree);
    (void) result;

    for (size_t i = 0; i < scene.source.size(); ++i)
    {
        EXPECT_DOUBLE_EQ(scene.source[i][0], sourceCopy[i][0]);
        EXPECT_DOUBLE_EQ(scene.target[i][1], targetCopy[i][1]);
    }
    EXPECT_EQ(&tree.getPointCloud(), &scene.target);
}

} // namespace lidar_viewer::tests::units
