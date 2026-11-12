#include "lidar_viewer/geometry/functions/EstimateRigidTransform.h"
#include "lidar_viewer/geometry/functions/TransformPointCloud.h"
#include "lidar_viewer/geometry/types/Correspondence.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <vector>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::functions::estimateRigidTransform;
using lidar_viewer::geometry::functions::transformPointCloud;
using lidar_viewer::geometry::types::Correspondence;
using lidar_viewer::geometry::types::PointCloud3D;
using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::linalg::Point3D;
using lidar_viewer::linalg::Vector3D;

namespace
{

constexpr double Pi = 3.14159265358979323846;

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

/// a pose with a rotation around all three axes and a translation
Transform3D<double> samplePose()
{
    return Transform3D<double>::fromTranslation(vec(1.0, -2.0, 0.5))
           * Transform3D<double>::fromRollPitchYaw(0.3, -0.5, 1.1);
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

/// root mean square distance between the transformed source and the target, index by index
double rmseOf(const Transform3D<double>& transform, const PointCloud3D<double>& source, const PointCloud3D<double>& target)
{
    double sum = 0.0;
    for (size_t i = 0; i < source.size(); ++i)
    {
        sum += linalg::squaredNorm(transform(source[i]) - target[i]);
    }
    return std::sqrt(sum / static_cast<double>(source.size()));
}

} // namespace

TEST(EstimateRigidTransformTest, RecoversAKnownPoseExactly)
{
    const auto source = randomCloud(60, 2.0, 1u);
    const auto pose = samplePose();
    const auto target = transformPointCloud(source, pose);

    const auto result = estimateRigidTransform(source, target);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-12);
    EXPECT_NEAR(result->rmse, 0.0, 1e-12);
}

TEST(EstimateRigidTransformTest, IdenticalCloudsGiveTheIdentity)
{
    const auto cloud = randomCloud(40, 1.0, 2u);

    const auto result = estimateRigidTransform(cloud, cloud);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, Transform3D<double>::identity(), 1e-12);
    EXPECT_NEAR(result->rmse, 0.0, 1e-12);
}

TEST(EstimateRigidTransformTest, RecoversAPureTranslation)
{
    const auto source = randomCloud(30, 1.0, 3u);
    const auto pose = Transform3D<double>::fromTranslation(vec(5.0, -3.0, 2.5));

    const auto result = estimateRigidTransform(source, transformPointCloud(source, pose));

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-12);
}

TEST(EstimateRigidTransformTest, RecoversPureRotationsAroundEachAxisIncludingAHalfTurn)
{
    const auto source = randomCloud(30, 1.0, 4u);
    for (const auto& axis : {vec(1, 0, 0), vec(0, 1, 0), vec(0, 0, 1), vec(1, 1, 1)})
    {
        for (const double angle : {0.1, 1.0, Pi / 2, Pi, -2.0})
        {
            const auto pose = Transform3D<double>::fromAxisAngle(axis, angle);

            const auto result = estimateRigidTransform(source, transformPointCloud(source, pose));

            ASSERT_TRUE(result.has_value());
            expectTransformNear(result->transform, pose, 1e-11);
        }
    }
}

TEST(EstimateRigidTransformTest, RecoversALargeTranslationAccurately)
{
    const auto source = randomCloud(40, 1.0, 5u);
    const auto pose = Transform3D<double>::fromTranslation(vec(1e6, -2e6, 3e6))
                      * Transform3D<double>::fromRollPitchYaw(0.4, 0.2, -0.7);

    const auto result = estimateRigidTransform(source, transformPointCloud(source, pose));

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-6);
}

TEST(EstimateRigidTransformTest, TheResultIsAlwaysAProperRotation)
{
    for (unsigned seed = 10; seed < 40; ++seed)
    {
        const auto source = randomCloud(25, 1.0, seed);
        const auto target = randomCloud(25, 1.0, seed + 1000);   // unrelated points: no exact fit exists

        const auto result = estimateRigidTransform(source, target);

        ASSERT_TRUE(result.has_value());
        EXPECT_TRUE(result->transform.isRotation(1e-9)) << "seed " << seed;
    }
}

TEST(EstimateRigidTransformTest, AMirrorImageIsFittedWithARotationAndNotAReflection)
{
    const auto source = randomCloud(50, 1.0, 6u);
    PointCloud3D<double> mirrored;
    for (const auto& p : source)
    {
        mirrored.push_back(point(-p[0], p[1], p[2]));
    }

    const auto result = estimateRigidTransform(source, mirrored);

    ASSERT_TRUE(result.has_value());
    EXPECT_TRUE(result->transform.isRotation(1e-9));
    EXPECT_GT(result->rmse, 0.1) << "a mirror image cannot be matched by a rotation";
}

TEST(EstimateRigidTransformTest, ThreePointsAreEnoughForAnExactFit)
{
    const PointCloud3D<double> source{point(0.0, 0.0, 0.0), point(1.0, 0.0, 0.0), point(0.0, 2.0, 0.0)};
    const auto pose = samplePose();

    const auto result = estimateRigidTransform(source, transformPointCloud(source, pose));

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-12);
}

TEST(EstimateRigidTransformTest, NoisyCorrespondencesGiveAnEstimateCloseToTheTruePose)
{
    const auto source = randomCloud(500, 2.0, 7u);
    const auto pose = samplePose();
    auto target = transformPointCloud(source, pose);
    std::mt19937 generator{99};
    std::normal_distribution<double> noise{0.0, 0.01};
    for (auto& p : target)
    {
        p = point(p[0] + noise(generator), p[1] + noise(generator), p[2] + noise(generator));
    }

    const auto result = estimateRigidTransform(source, target);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 0.01);
    EXPECT_NEAR(result->rmse, 0.01 * std::sqrt(3.0), 0.003);   // the noise level of three coordinates
}

TEST(EstimateRigidTransformTest, TheEstimateIsAMinimumOfTheError)
{
    const auto source = randomCloud(200, 2.0, 8u);
    auto target = transformPointCloud(source, samplePose());
    std::mt19937 generator{5};
    std::normal_distribution<double> noise{0.0, 0.05};
    for (auto& p : target)
    {
        p = point(p[0] + noise(generator), p[1] + noise(generator), p[2] + noise(generator));
    }
    const auto result = estimateRigidTransform(source, target);
    ASSERT_TRUE(result.has_value());

    std::uniform_real_distribution<double> small{-0.02, 0.02};
    for (int i = 0; i < 200; ++i)
    {
        const auto perturbation = Transform3D<double>::fromTranslation(vec(small(generator), small(generator), small(generator)))
                                  * Transform3D<double>::fromRollPitchYaw(small(generator), small(generator), small(generator));

        EXPECT_GE(rmseOf(perturbation * result->transform, source, target), result->rmse - 1e-12) << "perturbation " << i;
    }
}

TEST(EstimateRigidTransformTest, TheOrderOfThePointsDoesNotMatterWhenCorrespondencesNameThem)
{
    const auto source = randomCloud(30, 1.0, 9u);
    const auto pose = samplePose();
    const auto target = transformPointCloud(source, pose);
    // the target cloud is shuffled, the correspondences carry the pairing
    std::vector<size_t> order(target.size());
    std::iota(order.begin(), order.end(), size_t{0});
    std::mt19937 generator{3};
    std::shuffle(order.begin(), order.end(), generator);
    PointCloud3D<double> shuffled;
    std::vector<Correspondence> matches;
    for (size_t k = 0; k < order.size(); ++k)
    {
        shuffled.push_back(target[order[k]]);
        matches.push_back({order[k], k});
    }

    const auto result = estimateRigidTransform(source, shuffled, matches);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-12);
}

TEST(EstimateRigidTransformTest, OnlyTheMatchedPointsAreUsed)
{
    auto source = randomCloud(40, 1.0, 11u);
    const auto pose = samplePose();
    auto target = transformPointCloud(source, pose);
    std::vector<Correspondence> matches;
    for (size_t i = 0; i < 30; ++i)
    {
        matches.push_back({i, i});
    }
    for (size_t i = 30; i < 40; ++i)   // the last ten points are wrong on purpose and not matched
    {
        target[i] = point(100.0 * static_cast<double>(i), -50.0, 7.0);
    }

    const auto result = estimateRigidTransform(source, target, matches);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-12);
}

TEST(EstimateRigidTransformTest, CorrespondenceDistancesAreIgnored)
{
    const auto source = randomCloud(20, 1.0, 12u);
    const auto pose = samplePose();
    const auto target = transformPointCloud(source, pose);
    std::vector<Correspondence> matches;
    for (size_t i = 0; i < source.size(); ++i)
    {
        matches.push_back({i, i, 1e9});
    }

    const auto result = estimateRigidTransform(source, target, matches);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-12);
}

TEST(EstimateRigidTransformTest, WorksForFloatCloudsWithAFloatPrecisionTolerance)
{
    const auto source = randomCloud<float>(100, 2.0, 13u);
    const auto pose = samplePose();
    const auto target = transformPointCloud(source, pose);

    const auto result = estimateRigidTransform(source, target);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, pose, 1e-5);
    EXPECT_LT(result->rmse, 1e-5);
}

TEST(EstimateRigidTransformTest, NoCorrespondencesGiveNothing)
{
    const auto cloud = randomCloud(10, 1.0, 14u);

    EXPECT_FALSE(estimateRigidTransform(cloud, cloud, {}).has_value());
    EXPECT_FALSE(estimateRigidTransform(PointCloud3D<double>{}, PointCloud3D<double>{}).has_value());
}

TEST(EstimateRigidTransformTest, ASingleCorrespondenceGivesAPureTranslation)
{
    const PointCloud3D<double> source{point(1.0, 2.0, 3.0)};
    const PointCloud3D<double> target{point(4.0, 0.0, -1.0)};

    const auto result = estimateRigidTransform(source, target);

    ASSERT_TRUE(result.has_value());
    expectTransformNear(result->transform, Transform3D<double>::fromTranslation(vec(3.0, -2.0, -4.0)), 1e-12);
    EXPECT_NEAR(result->rmse, 0.0, 1e-12);
}

TEST(EstimateRigidTransformTest, TwoCorrespondencesAreMappedExactly)
{
    const PointCloud3D<double> source{point(0.0, 0.0, 0.0), point(1.0, 2.0, 2.0)};
    const auto pose = samplePose();

    const auto result = estimateRigidTransform(source, transformPointCloud(source, pose));

    ASSERT_TRUE(result.has_value());
    EXPECT_TRUE(result->transform.isRotation(1e-9));
    EXPECT_NEAR(result->rmse, 0.0, 1e-12);   // the rotation around the line through the points is free
    EXPECT_NEAR(result->singularValues[1], 0.0, 1e-12);
}

TEST(EstimateRigidTransformTest, PointsOnALineHaveOneSignificantSingularValue)
{
    PointCloud3D<double> source;
    for (int i = -5; i <= 5; ++i)
    {
        source.push_back(point(1.0 * i, 2.0 * i, 3.0 * i));
    }
    const auto pose = samplePose();

    const auto result = estimateRigidTransform(source, transformPointCloud(source, pose));

    ASSERT_TRUE(result.has_value());
    EXPECT_GT(result->singularValues[0], 1.0);
    EXPECT_NEAR(result->singularValues[1], 0.0, 1e-9);
    EXPECT_NEAR(result->singularValues[2], 0.0, 1e-9);
    EXPECT_TRUE(result->transform.isRotation(1e-9));
    EXPECT_NEAR(result->rmse, 0.0, 1e-9);   // fitted although the rotation around the line is arbitrary
}

TEST(EstimateRigidTransformTest, PointsInAPlaneStillDetermineThePose)
{
    PointCloud3D<double> source = randomCloud(60, 2.0, 15u);
    for (auto& p : source)
    {
        p = point(p[0], p[1], 0.0);   // flatten onto the z = 0 plane
    }
    const auto pose = samplePose();

    const auto result = estimateRigidTransform(source, transformPointCloud(source, pose));

    ASSERT_TRUE(result.has_value());
    EXPECT_NEAR(result->singularValues[2], 0.0, 1e-9);
    EXPECT_GT(result->singularValues[1], 1.0);
    expectTransformNear(result->transform, pose, 1e-10);
}

TEST(EstimateRigidTransformTest, SingularValuesOfARoundCloudAreAllSignificant)
{
    const auto source = randomCloud(200, 1.0, 16u);

    const auto result = estimateRigidTransform(source, transformPointCloud(source, samplePose()));

    ASSERT_TRUE(result.has_value());
    EXPECT_GT(result->singularValues[2], 1.0);
    EXPECT_GE(result->singularValues[0], result->singularValues[1]);
    EXPECT_GE(result->singularValues[1], result->singularValues[2]);
}

TEST(EstimateRigidTransformTest, ACorrespondenceOutsideTheCloudsThrows)
{
    const auto cloud = randomCloud(5, 1.0, 17u);

    EXPECT_THROW(static_cast<void>(estimateRigidTransform(cloud, cloud, {{0, 5}})), std::out_of_range);
    EXPECT_THROW(static_cast<void>(estimateRigidTransform(cloud, cloud, {{7, 0}})), std::out_of_range);
}

TEST(EstimateRigidTransformTest, CloudsOfDifferentSizesThrowInTheIndexAlignedForm)
{
    EXPECT_THROW(static_cast<void>(estimateRigidTransform(randomCloud(5, 1.0, 18u), randomCloud(6, 1.0, 19u))),
                 std::invalid_argument);
}

TEST(EstimateRigidTransformTest, DoesNotModifyTheClouds)
{
    const auto source = randomCloud(10, 1.0, 20u);
    const auto target = transformPointCloud(source, samplePose());
    const auto sourceCopy = source;
    const auto targetCopy = target;

    const auto result = estimateRigidTransform(source, target);
    (void) result;

    for (size_t i = 0; i < source.size(); ++i)
    {
        EXPECT_DOUBLE_EQ(source[i][0], sourceCopy[i][0]);
        EXPECT_DOUBLE_EQ(target[i][2], targetCopy[i][2]);
    }
}

} // namespace lidar_viewer::tests::units
