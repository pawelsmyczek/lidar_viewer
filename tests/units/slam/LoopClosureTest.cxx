#include "SyntheticRoom.h"

#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/slam/LoopClosure.h"
#include "lidar_viewer/slam/PoseGraph.h"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::slam::blendCorrections;
using lidar_viewer::slam::closeLoops;
using lidar_viewer::slam::findLoopClosures;
using lidar_viewer::slam::Keyframe;
using lidar_viewer::slam::logRotation;
using lidar_viewer::slam::LoopClosureParams;
using room::vec;

namespace
{

constexpr double Pi = room::Pi;

/// the pose on a circle of 0.3 m radius round the origin, looking along the circle's own z axis: after `degrees` of the turn
Transform3D<double> onCircle(const double degrees)
{
    return Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), degrees * Pi / 180.0)
           * Transform3D<double>::fromTranslation(vec(0.0, 0.0, 0.3));
}

double angleOf(const Transform3D<double>& transform)
{
    return linalg::norm(logRotation(transform.rotation()));
}

double distanceOf(const Transform3D<double>& a, const Transform3D<double>& b)
{
    return linalg::norm(a.translation() - b.translation());
}

/// The keyframes of `count` steps of `stepDegrees` round the circle, with the scans seen from the true poses and the poses
/// integrated from motions which have a bias: a little too much turn and too long a step.
std::vector<Keyframe> keyframes(const std::size_t count, const double stepDegrees, const double turnBias, const double lengthBias,
                                std::vector<Transform3D<double>>* truth = nullptr)
{
    std::vector<Keyframe> result;
    Transform3D<double> estimated;
    for (std::size_t k = 0; k < count; ++k)
    {
        const auto real = onCircle(stepDegrees * static_cast<double>(k));
        if (truth != nullptr) { truth->push_back(onCircle(0.0).inverse() * real); }   // in the frame of the first keyframe, as the map is
        if (k > 0)
        {
            const auto step = onCircle(stepDegrees * static_cast<double>(k - 1)).inverse() * real;
            // the bias: the same motion turned a little more and moved a little farther
            const auto turn = linalg::norm(logRotation(step.rotation()));
            const auto axis = logRotation(step.rotation());
            const auto biased = Transform3D<double>{Transform3D<double>::fromAxisAngle(axis, turn * (1.0 + turnBias)).rotation(),
                                                    step.translation() * (1.0 + lengthBias)};
            estimated = estimated * biased;
        }
        Keyframe keyframe;
        keyframe.frame = k;
        keyframe.pose = estimated;
        const auto scan = room::scanAt(real);   // what the sensor saw: from the true pose
        for (std::size_t i = 0; i < scan.points.size(); i += 2)   // every other point, as the mapper keeps them
        {
            keyframe.scan.points.push_back(scan.points[i]);
            keyframe.scan.normals.push_back(scan.normals[i]);
        }
        result.push_back(std::move(keyframe));
    }
    return result;
}

LoopClosureParams roomParams()
{
    LoopClosureParams params;
    params.minSeparation = 20;
    params.checkEvery = 1;
    params.voxelSize = 0.05;
    params.maxDistance = 1.0;
    return params;
}

} // namespace

TEST(LoopClosureTest, FindsTheLoopWhereThePathComesBackAndMeasuresItAccurately)
{
    std::vector<Transform3D<double>> truth;
    const auto frames = keyframes(61, 6.0, 0.02, 0.08, &truth);   // a full circle: the last keyframe is where the first is
    ASSERT_GT(angleOf(frames.back().pose.inverse() * truth.back()), 0.1) << "the estimate really has drifted (7 degrees)";

    const auto loops = findLoopClosures(frames, roomParams());

    ASSERT_FALSE(loops.empty());
    for (const auto& loop : loops)
    {
        EXPECT_LT(loop.from, 10u);
        EXPECT_GT(loop.to, 50u);
        const auto expected = truth[loop.from].inverse() * truth[loop.to];   // the real pose of `to` in the frame of `from`
        EXPECT_LT(angleOf(loop.measurement.inverse() * expected), 0.01) << "the rotation of the loop is found within half a degree, "
                                                                        << loop.from << " -> " << loop.to;
        EXPECT_LT(distanceOf(loop.measurement, expected), 0.05) << "and the translation within a few centimetres";
        EXPECT_LT(loop.rmse, 0.02);
        EXPECT_GE(loop.overlap, 0.5);
        EXPECT_GT(loop.correctionAngle, 0.05) << "it had to correct the drift of the rotation";
    }
}

TEST(LoopClosureTest, CorrectingWithTheLoopsPullsTheEndBackToTheStart)
{
    std::vector<Transform3D<double>> truth;
    const auto frames = keyframes(61, 6.0, 0.02, 0.08, &truth);
    const auto loops = findLoopClosures(frames, roomParams());
    ASSERT_FALSE(loops.empty());

    const auto result = closeLoops(frames, loops, roomParams());

    ASSERT_EQ(result.poses.size(), frames.size());
    // the end of the path is where it really was
    EXPECT_LT(angleOf(result.poses.back().inverse() * truth.back()), 0.02) << "it was 7 degrees off";
    EXPECT_LT(distanceOf(result.poses.back(), truth.back()), 0.05);
    EXPECT_LT(result.graph.finalCost, 0.05 * result.graph.initialCost);
    EXPECT_GT(result.graph.iterations, 0u);
    // the rotation of the whole path is much better; the translation is as good as the loops are (a few centimetres)
    double rotationBefore = 0.0, rotationAfter = 0.0, translationAfter = 0.0;
    for (std::size_t k = 0; k < frames.size(); ++k)
    {
        rotationBefore += angleOf(frames[k].pose.inverse() * truth[k]);
        rotationAfter += angleOf(result.poses[k].inverse() * truth[k]);
        translationAfter = std::max(translationAfter, distanceOf(result.poses[k], truth[k]));
    }
    EXPECT_LT(rotationAfter, 0.2 * rotationBefore);
    EXPECT_LT(translationAfter, 0.06);
    EXPECT_EQ(distanceOf(result.poses.front(), truth.front()), 0.0) << "the first keyframe stays";
    EXPECT_EQ(angleOf(result.poses.front().inverse() * truth.front()), 0.0);
}

TEST(LoopClosureTest, NoLoopWhenThePathDoesNotComeBack)
{
    const auto frames = keyframes(25, 5.0, 0.02, 0.08);   // 120 degrees only: nothing is seen twice

    const auto loops = findLoopClosures(frames, roomParams());

    EXPECT_TRUE(loops.empty());
}

TEST(LoopClosureTest, ConsecutiveKeyframesAreNotALoop)
{
    const auto frames = keyframes(30, 2.0, 0.0, 0.0);   // slow: all the keyframes see much the same
    auto params = roomParams();
    params.minSeparation = 100;   // more than the path has

    EXPECT_TRUE(findLoopClosures(frames, params).empty());
}

TEST(LoopClosureTest, KeyframesTooFarApartOrTurnedAgainstEachOtherAreNotCandidates)
{
    const auto frames = keyframes(61, 6.0, 0.02, 0.08);
    auto params = roomParams();

    params.maxDistance = 0.001;
    EXPECT_TRUE(findLoopClosures(frames, params).empty()) << "no pose is that close";

    params = roomParams();
    params.maxAngle = 0.001;
    EXPECT_TRUE(findLoopClosures(frames, params).empty()) << "no pose is turned that little against another";
}

TEST(LoopClosureTest, ARegistrationWhichAsksForTooLargeACorrectionIsRefused)
{
    const auto frames = keyframes(61, 6.0, 0.02, 0.08);
    auto params = roomParams();
    params.maxCorrection = 0.0005;   // less than the drift

    EXPECT_TRUE(findLoopClosures(frames, params).empty());
}

TEST(LoopClosureTest, FewKeyframesGiveNoLoops)
{
    EXPECT_TRUE(findLoopClosures({}, roomParams()).empty());
    EXPECT_TRUE(findLoopClosures(keyframes(5, 6.0, 0.0, 0.0), roomParams()).empty());
}

TEST(LoopClosureTest, WithoutLoopsThePathStaysAsItWas)
{
    const auto frames = keyframes(20, 6.0, 0.02, 0.08);

    const auto result = closeLoops(frames, {}, roomParams());

    ASSERT_EQ(result.poses.size(), frames.size());
    for (std::size_t k = 0; k < frames.size(); ++k) { EXPECT_LT(distanceOf(result.poses[k], frames[k].pose), 1e-9); }
    EXPECT_TRUE(result.loops.empty());
}

TEST(BlendCorrectionsTest, ReturnsTheEndsAndTheMiddle)
{
    const auto before = Transform3D<double>::fromTranslation(vec(0.1, 0.0, 0.0))
                        * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), 10.0 * Pi / 180.0);
    const auto after = Transform3D<double>::fromTranslation(vec(0.3, 0.2, 0.0))
                       * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), 30.0 * Pi / 180.0);

    const auto start = blendCorrections(before, after, 0.0);
    const auto end = blendCorrections(before, after, 1.0);
    const auto middle = blendCorrections(before, after, 0.5);

    EXPECT_LT(distanceOf(start, before), 1e-12);
    EXPECT_LT(angleOf(start.inverse() * before), 1e-9);
    EXPECT_LT(distanceOf(end, after), 1e-12);
    EXPECT_LT(angleOf(end.inverse() * after), 1e-9);
    EXPECT_NEAR(middle.translation()[0], 0.2, 1e-12);
    EXPECT_NEAR(middle.translation()[1], 0.1, 1e-12);
    EXPECT_NEAR(angleOf(middle), 20.0 * Pi / 180.0, 1e-9) << "halfway between 10 and 30 degrees";
}

TEST(BlendCorrectionsTest, FractionIsLimitedToTheRange)
{
    const auto a = Transform3D<double>::fromTranslation(vec(0.0, 0.0, 0.0));
    const auto b = Transform3D<double>::fromTranslation(vec(1.0, 0.0, 0.0));

    EXPECT_NEAR(blendCorrections(a, b, -3.0).translation()[0], 0.0, 1e-12);
    EXPECT_NEAR(blendCorrections(a, b, 7.0).translation()[0], 1.0, 1e-12);
}

} // namespace lidar_viewer::tests::units
