#include "lidar_viewer/geometry/functions/TransformPointCloud.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"
#include "lidar_viewer/slam/LidarOdometry.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <random>
#include <set>
#include <string>
#include <thread>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::functions::transformPointCloud;
using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::linalg::Point3D;
using lidar_viewer::linalg::Vector3D;
using lidar_viewer::slam::Cloud;
using lidar_viewer::slam::LidarOdometry;
using lidar_viewer::slam::OdometryParams;
using lidar_viewer::slam::StepOutcome;
using lidar_viewer::slam::Timestamp;
using namespace std::chrono_literals;

namespace
{

Vector3D<double> vec(double x, double y, double z)
{
    return Vector3D<double>{std::array<double, 3>{x, y, z}};
}

Cloud randomCloud(const size_t size, const double extent, const unsigned seed)
{
    std::mt19937 generator{seed};
    std::uniform_real_distribution<double> coordinate{-extent, extent};
    Cloud cloud;
    for (size_t i = 0; i < size; ++i)
    {
        cloud.push_back(Point3D<float>{std::array<float, 3>{static_cast<float>(coordinate(generator)),
                                                            static_cast<float>(coordinate(generator)),
                                                            static_cast<float>(coordinate(generator))}});
    }
    return cloud;
}

/// the scene, fixed in the world
const Cloud& world()
{
    static const Cloud cloud = randomCloud(2000, 1.0, 1u);
    return cloud;
}

/// what a sensor standing at `pose` in the world sees: the scene in the frame of the sensor
Cloud scanAt(const Transform3D<double>& pose)
{
    return transformPointCloud(world(), pose.inverse());
}

/// a slow, smooth movement of the sensor: the pose of the k-th scan
Transform3D<double> poseOf(const int k)
{
    return Transform3D<double>::fromTranslation(vec(0.01 * k, 0.0, 0.005 * k))
           * Transform3D<double>::fromRollPitchYaw(0.0, 0.005 * k, 0.0);
}

Timestamp at(const int milliseconds)
{
    return Timestamp{} + 1s + std::chrono::milliseconds{milliseconds};
}

void expectPoseNear(const Transform3D<double>& actual, const Transform3D<double>& expected, const double tolerance)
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

/// A scan which cannot be registered with the scenes above: the same scene, far away from them (the
/// matching distance is 0.3 m). Clouds are single precision, so the further, the coarser the points
/// are: a hundred metres leaves about 1e-5, which is enough to be unregisterable, not to measure with.
Cloud farAwayScan(const double metres = 100.0)
{
    return scanAt(Transform3D<double>::fromTranslation(vec(metres, 0.0, 0.0)));
}

} // namespace

TEST(LidarOdometryTest, TheFirstScanBecomesTheReferenceAtTheOrigin)
{
    LidarOdometry odometry;

    const auto step = odometry.update(scanAt(poseOf(0)), at(0));

    EXPECT_EQ(step.outcome, StepOutcome::First);
    EXPECT_FALSE(step.registered);
    expectPoseNear(odometry.pose(), Transform3D<double>::identity(), 0.0);
    ASSERT_EQ(odometry.trajectory().size(), 1u);
    EXPECT_EQ(odometry.trajectory()[0].timestamp, at(0));
    EXPECT_FALSE(odometry.trajectory()[0].afterReset);
    EXPECT_EQ(odometry.count(StepOutcome::First), 1u);
}

TEST(LidarOdometryTest, FollowsASensorMovingAlongASmoothPath)
{
    LidarOdometry odometry;

    for (int k = 0; k < 15; ++k)
    {
        const auto step = odometry.update(scanAt(poseOf(k)), at(50 * k));
        EXPECT_EQ(step.outcome, k == 0 ? StepOutcome::First : StepOutcome::Accepted) << "scan " << k;
    }

    // the frame of the world is the frame of the first scan, which is poseOf(0): the identity
    expectPoseNear(odometry.pose(), poseOf(14), 1e-5);
    const auto path = odometry.trajectory();
    ASSERT_EQ(path.size(), 15u);
    for (int k = 0; k < 15; ++k)
    {
        expectPoseNear(path[k].pose, poseOf(k), 1e-5);
        EXPECT_EQ(path[k].timestamp, at(50 * k));
    }
}

TEST(LidarOdometryTest, AnAcceptedStepReportsTheSpeedAndTheTurnRate)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));

    const auto step = odometry.update(scanAt(poseOf(1)), at(50));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    EXPECT_TRUE(step.registered);
    EXPECT_NEAR(step.seconds, 0.05, 1e-9);
    EXPECT_NEAR(step.speed, std::sqrt(0.01 * 0.01 + 0.005 * 0.005) / 0.05, 1e-4);
    EXPECT_NEAR(step.turnRate, 0.005 * 180.0 / 3.14159265358979 / 0.05, 1e-2);
    EXPECT_EQ(step.icp.status, geometry::functions::IcpStatus::Converged);
    EXPECT_FALSE(step.referenceReset);
}

TEST(LidarOdometryTest, ScansWithTooFewPointsAreSkipped)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));
    Cloud sparse = scanAt(poseOf(1));
    sparse.resize(50);

    const auto step = odometry.update(std::move(sparse), at(50));

    EXPECT_EQ(step.outcome, StepOutcome::SkippedSparse);
    EXPECT_FALSE(step.registered);
    EXPECT_EQ(odometry.trajectory().size(), 1u);
    EXPECT_EQ(odometry.count(StepOutcome::SkippedSparse), 1u);
}

TEST(LidarOdometryTest, AnEmptyScanIsSkipped)
{
    LidarOdometry odometry;

    EXPECT_EQ(odometry.update(Cloud{}, at(0)).outcome, StepOutcome::SkippedSparse);
    EXPECT_EQ(odometry.update(scanAt(poseOf(0)), at(50)).outcome, StepOutcome::First) << "a skipped scan is not a reference";
}

TEST(LidarOdometryTest, TheScanAfterSkippedOnesIsRegisteredWithTheLastGoodScan)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));
    odometry.update(Cloud{}, at(50));
    odometry.update(Cloud{}, at(100));

    const auto step = odometry.update(scanAt(poseOf(3)), at(150));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    EXPECT_NEAR(step.seconds, 0.15, 1e-9) << "the time counts from the reference, not from the previous scan";
    expectPoseNear(odometry.pose(), poseOf(3), 1e-5);
}

TEST(LidarOdometryTest, ATimestampWhichDoesNotIncreaseIsRejected)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(100));

    const auto same = odometry.update(scanAt(poseOf(1)), at(100));
    const auto earlier = odometry.update(scanAt(poseOf(1)), at(50));

    EXPECT_EQ(same.outcome, StepOutcome::BadTimestamp);
    EXPECT_EQ(earlier.outcome, StepOutcome::BadTimestamp);
    EXPECT_FALSE(same.registered);
    EXPECT_EQ(odometry.trajectory().size(), 1u);
}

TEST(LidarOdometryTest, AScanWhichCannotBeRegisteredIsRejectedAndThePoseStays)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));
    odometry.update(scanAt(poseOf(1)), at(50));
    const auto before = odometry.pose();

    const auto step = odometry.update(farAwayScan(), at(100));

    EXPECT_EQ(step.outcome, StepOutcome::RejectedIcp);
    EXPECT_TRUE(step.registered);
    EXPECT_EQ(step.icp.status, geometry::functions::IcpStatus::TooFewCorrespondences);
    expectPoseNear(odometry.pose(), before, 0.0);
    EXPECT_EQ(odometry.trajectory().size(), 2u);
}

TEST(LidarOdometryTest, TheOldReferenceIsKeptSoTheNextGoodScanIsAcceptedAgain)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));
    odometry.update(scanAt(poseOf(1)), at(50));
    ASSERT_EQ(odometry.update(farAwayScan(), at(100)).outcome, StepOutcome::RejectedIcp);

    const auto step = odometry.update(scanAt(poseOf(3)), at(150));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    EXPECT_NEAR(step.seconds, 0.1, 1e-9) << "registered with the scan at 50 ms, not with the rejected one";
    expectPoseNear(odometry.pose(), poseOf(3), 1e-5);
}

TEST(LidarOdometryTest, ARegistrationWhichUsedUpItsIterationsIsAcceptedWhenTheChecksPass)
{
    OdometryParams params;
    params.icp.maxIterations = 1;       // not enough to settle
    params.maxResidual = 1.0;           // the error after one iteration is not what this test is about
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));

    const auto step = odometry.update(scanAt(poseOf(4)), at(200));

    EXPECT_EQ(step.icp.status, geometry::functions::IcpStatus::MaxIterations);
    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    EXPECT_EQ(odometry.trajectory().size(), 2u);
}

TEST(LidarOdometryTest, ARegistrationWhichUsedUpItsIterationsIsRejectedWhenTheParameterSaysSo)
{
    OdometryParams params;
    params.icp.maxIterations = 1;
    params.maxResidual = 1.0;
    params.acceptIterationLimit = false;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));

    const auto step = odometry.update(scanAt(poseOf(4)), at(200));

    EXPECT_EQ(step.icp.status, geometry::functions::IcpStatus::MaxIterations);
    EXPECT_EQ(step.outcome, StepOutcome::RejectedIcp);
    expectPoseNear(odometry.pose(), Transform3D<double>::identity(), 0.0);
}

TEST(LidarOdometryTest, TooFewPairsAreRejectedWhateverTheIterationLimitSetting)
{
    OdometryParams params;
    params.acceptIterationLimit = true;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));

    EXPECT_EQ(odometry.update(farAwayScan(), at(50)).outcome, StepOutcome::RejectedIcp);
}

TEST(LidarOdometryTest, AScanWithAnErrorAboveTheLimitIsRejected)
{
    OdometryParams params;
    params.maxResidual = 1e-6;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));
    Cloud noisy = scanAt(poseOf(1));
    std::mt19937 generator{4};
    std::normal_distribution<float> noise{0.f, 0.002f};
    for (auto& p : noisy)
    {
        p = Point3D<float>{std::array<float, 3>{p[0] + noise(generator), p[1] + noise(generator), p[2] + noise(generator)}};
    }

    const auto step = odometry.update(std::move(noisy), at(50));

    EXPECT_EQ(step.outcome, StepOutcome::RejectedResidual);
    EXPECT_GT(step.icp.rmse, 1e-6);
    expectPoseNear(odometry.pose(), Transform3D<double>::identity(), 0.0);
}

TEST(LidarOdometryTest, AScanWhichMostlyFindsNoPartnerIsRejected)
{
    OdometryParams params;
    params.minOverlap = 0.8;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));
    Cloud scan = scanAt(poseOf(1));
    for (const auto& p : randomCloud(4000, 8.0, 9u))   // as many stray points far from the scene as there are real ones
    {
        if (std::abs(p[0]) > 3.0f || std::abs(p[1]) > 3.0f || std::abs(p[2]) > 3.0f)
        {
            scan.push_back(p);
        }
    }
    ASSERT_GT(scan.size(), 3000u);
    const auto scanSize = scan.size();

    const auto step = odometry.update(std::move(scan), at(50));

    EXPECT_EQ(step.outcome, StepOutcome::RejectedOverlap);
    EXPECT_EQ(step.icp.status, geometry::functions::IcpStatus::Converged) << "the registration itself was fine";
    EXPECT_LT(static_cast<double>(step.icp.inliers) / static_cast<double>(scanSize), 0.8);
}

TEST(LidarOdometryTest, AMotionFasterThanTheSpeedLimitIsRejected)
{
    LidarOdometry odometry;   // up to 1 m/s
    odometry.update(scanAt(poseOf(0)), at(0));

    // the same 11 mm step, but in a millisecond: 11 m/s
    const auto step = odometry.update(scanAt(poseOf(1)), at(1));

    EXPECT_EQ(step.outcome, StepOutcome::RejectedMotion);
    EXPECT_GT(step.speed, 1.0);
    EXPECT_TRUE(step.registered);
    expectPoseNear(odometry.pose(), Transform3D<double>::identity(), 0.0);
}

TEST(LidarOdometryTest, ATurnFasterThanTheTurnRateLimitIsRejected)
{
    OdometryParams params;
    params.maxTurnRate = 5.0;   // degrees per second
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));

    const auto turned = scanAt(Transform3D<double>::fromRollPitchYaw(0.0, 0.03, 0.0));   // 1.7 degrees in 50 ms: 34 deg/s
    const auto step = odometry.update(turned, at(50));

    EXPECT_EQ(step.outcome, StepOutcome::RejectedMotion);
    EXPECT_GT(step.turnRate, 5.0);
    EXPECT_LT(step.speed, 1.0) << "only the turn is too fast";
}

TEST(LidarOdometryTest, TheSameMotionIsAcceptedWhenTheLimitsAllowIt)
{
    OdometryParams params;
    params.maxSpeed = 100.0;
    params.maxTurnRate = 10000.0;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));

    EXPECT_EQ(odometry.update(scanAt(poseOf(1)), at(1)).outcome, StepOutcome::Accepted);
}

TEST(LidarOdometryTest, AfterTooManyRejectionsInARowTheLatestScanBecomesTheReference)
{
    OdometryParams params;
    params.maxConsecutiveRejections = 2;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));
    odometry.update(scanAt(poseOf(1)), at(50));
    const auto poseBefore = odometry.pose();

    const auto first = odometry.update(farAwayScan(), at(100));
    const auto second = odometry.update(farAwayScan(), at(150));

    EXPECT_FALSE(first.referenceReset);
    EXPECT_TRUE(second.referenceReset);
    expectPoseNear(odometry.pose(), poseBefore, 0.0);   // the pose is kept: the sensor is assumed not to have moved
    const auto path = odometry.trajectory();
    ASSERT_EQ(path.size(), 3u);
    EXPECT_TRUE(path.back().afterReset);
    EXPECT_EQ(path.back().timestamp, at(150));
}

TEST(LidarOdometryTest, TrackingContinuesFromTheNewReferenceAfterAReset)
{
    OdometryParams params;
    params.maxConsecutiveRejections = 2;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));
    odometry.update(farAwayScan(10.0), at(50));
    odometry.update(farAwayScan(10.0), at(100));   // the reset: the far away scan is the reference now, at the pose of the origin

    // the sensor moves 1 cm and 5 mm from the far away spot
    const auto step = odometry.update(scanAt(Transform3D<double>::fromTranslation(vec(10.01, 0.0, 0.005))), at(150));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted);
    // the reference was put at the pose of the origin, so the pose is the motion from the far away spot
    expectPoseNear(odometry.pose(), Transform3D<double>::fromTranslation(vec(0.01, 0.0, 0.005)), 1e-5);
}

TEST(LidarOdometryTest, WithoutALimitTheReferenceIsNeverReset)
{
    OdometryParams params;
    params.maxConsecutiveRejections = 0;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));
    for (int i = 1; i <= 20; ++i)
    {
        EXPECT_FALSE(odometry.update(farAwayScan(), at(50 * i)).referenceReset);
    }

    const auto step = odometry.update(scanAt(poseOf(1)), at(1100));

    EXPECT_EQ(step.outcome, StepOutcome::Accepted) << "still registered with the first scan";
    EXPECT_EQ(odometry.trajectory().size(), 2u);
}

TEST(LidarOdometryTest, AnAcceptedScanResetsTheCountOfRejectionsInARow)
{
    OdometryParams params;
    params.maxConsecutiveRejections = 3;
    LidarOdometry odometry{params};
    odometry.update(scanAt(poseOf(0)), at(0));

    odometry.update(farAwayScan(), at(50));
    odometry.update(farAwayScan(), at(100));
    odometry.update(scanAt(poseOf(2)), at(150));          // accepted: the count starts again
    odometry.update(farAwayScan(), at(200));
    const auto step = odometry.update(farAwayScan(), at(250));

    EXPECT_FALSE(step.referenceReset) << "two rejections in a row after an accepted scan are fewer than three";
}

TEST(LidarOdometryTest, TheCountersFollowTheOutcomes)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));          // first
    odometry.update(scanAt(poseOf(1)), at(50));         // accepted
    odometry.update(scanAt(poseOf(2)), at(100));        // accepted
    odometry.update(Cloud{}, at(150));                  // skipped
    odometry.update(farAwayScan(), at(200));            // rejected_icp
    odometry.update(scanAt(poseOf(3)), at(100));        // bad timestamp

    EXPECT_EQ(odometry.count(StepOutcome::First), 1u);
    EXPECT_EQ(odometry.count(StepOutcome::Accepted), 2u);
    EXPECT_EQ(odometry.count(StepOutcome::SkippedSparse), 1u);
    EXPECT_EQ(odometry.count(StepOutcome::RejectedIcp), 1u);
    EXPECT_EQ(odometry.count(StepOutcome::BadTimestamp), 1u);
    EXPECT_EQ(odometry.count(StepOutcome::RejectedMotion), 0u);
}

TEST(LidarOdometryTest, TheSnapshotHoldsTheLatestPairOfScansAndTheirResult)
{
    LidarOdometry odometry;
    EXPECT_EQ(odometry.snapshot().scans, 0u);
    EXPECT_EQ(odometry.snapshot().reference, nullptr);
    const auto first = scanAt(poseOf(0));
    const auto second = scanAt(poseOf(1));
    odometry.update(first, at(0));

    odometry.update(second, at(50));

    const auto snapshot = odometry.snapshot();
    EXPECT_EQ(snapshot.scans, 2u);
    ASSERT_NE(snapshot.reference, nullptr);
    ASSERT_NE(snapshot.current, nullptr);
    EXPECT_EQ(snapshot.reference->size(), first.size());
    EXPECT_FLOAT_EQ((*snapshot.reference)[7][0], first[7][0]) << "the reference the step used: the first scan";
    EXPECT_FLOAT_EQ((*snapshot.current)[7][1], second[7][1]);
    EXPECT_EQ(snapshot.step.outcome, StepOutcome::Accepted);
    expectPoseNear(snapshot.pose, odometry.pose(), 0.0);
}

TEST(LidarOdometryTest, ASnapshotStaysValidWhileTheOdometryMovesOn)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));
    odometry.update(scanAt(poseOf(1)), at(50));
    const auto old = odometry.snapshot();
    const auto referenceSize = old.reference->size();
    const float referenceValue = (*old.reference)[3][2];

    for (int k = 2; k < 8; ++k)
    {
        odometry.update(scanAt(poseOf(k)), at(50 * k));
    }

    EXPECT_EQ(old.reference->size(), referenceSize);
    EXPECT_FLOAT_EQ((*old.reference)[3][2], referenceValue);
    EXPECT_EQ(old.step.outcome, StepOutcome::Accepted);
    EXPECT_EQ(old.scans, 2u);
}

TEST(LidarOdometryTest, TheSnapshotOfARejectedScanShowsWhatWasRejected)
{
    LidarOdometry odometry;
    odometry.update(scanAt(poseOf(0)), at(0));

    odometry.update(farAwayScan(), at(50));

    const auto snapshot = odometry.snapshot();
    EXPECT_EQ(snapshot.step.outcome, StepOutcome::RejectedIcp);
    ASSERT_NE(snapshot.reference, nullptr);
    ASSERT_NE(snapshot.current, nullptr);
    EXPECT_NE(snapshot.reference.get(), snapshot.current.get());
}

TEST(LidarOdometryTest, OtherThreadsCanReadWhileTheOdometryIsUpdated)
{
    LidarOdometry odometry;
    std::atomic<bool> done{false};
    std::atomic<size_t> reads{0};
    std::thread reader{[&]
    {
        while (!done.load())
        {
            const auto snapshot = odometry.snapshot();
            if (snapshot.current)
            {
                EXPECT_FALSE(snapshot.current->empty());
            }
            (void) odometry.pose();
            EXPECT_LE(odometry.trajectory().size(), 41u);
            (void) odometry.count(StepOutcome::Accepted);
            ++reads;
        }
    }};

    for (int k = 0; k < 40; ++k)
    {
        odometry.update(scanAt(poseOf(k)), at(50 * k));
    }
    done = true;
    reader.join();

    EXPECT_EQ(odometry.snapshot().scans, 40u);
    EXPECT_EQ(odometry.count(StepOutcome::Accepted), 39u);
    EXPECT_GT(reads.load(), 0u);
}

TEST(LidarOdometryTest, EveryOutcomeHasADistinctName)
{
    std::set<std::string> names;
    for (size_t i = 0; i < slam::StepOutcomeCount; ++i)
    {
        names.insert(slam::toString(static_cast<StepOutcome>(i)));
    }

    EXPECT_EQ(names.size(), slam::StepOutcomeCount);
    EXPECT_EQ(names.count("?"), 0u);
}

TEST(LidarOdometryTest, TheParametersAreKept)
{
    OdometryParams params;
    params.maxSpeed = 3.0;
    params.minPoints = 77;

    const LidarOdometry odometry{params};

    EXPECT_DOUBLE_EQ(odometry.params().maxSpeed, 3.0);
    EXPECT_EQ(odometry.params().minPoints, 77u);
}

} // namespace lidar_viewer::tests::units
