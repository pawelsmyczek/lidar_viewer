#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Vector.h"
#include "lidar_viewer/slam/PoseGraph.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <random>
#include <stdexcept>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::types::Transform3D;
using lidar_viewer::linalg::Vector3D;
using lidar_viewer::slam::logRotation;
using lidar_viewer::slam::PoseGraph;
using lidar_viewer::slam::PoseGraphEdge;

namespace
{

constexpr double Pi = 3.14159265358979323846;

Vector3D<double> vec(const double x, const double y, const double z)
{
    return Vector3D<double>{std::array<double, 3>{x, y, z}};
}

/// the motion of one step of a ring: a turn about the vertical axis and a step forward (in the frame of the sensor)
Transform3D<double> stepOf(const double yawDegrees, const double forward, const double pitchDegrees = 0.0)
{
    return Transform3D<double>::fromTranslation(vec(0.0, 0.0, forward))
           * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), yawDegrees * Pi / 180.0)
           * Transform3D<double>::fromAxisAngle(vec(1.0, 0.0, 0.0), pitchDegrees * Pi / 180.0);
}

double rotationDifference(const Transform3D<double>& a, const Transform3D<double>& b)
{
    return linalg::norm(logRotation(a.rotation().transpose() * b.rotation()));
}

double translationDifference(const Transform3D<double>& a, const Transform3D<double>& b)
{
    return linalg::norm(a.translation() - b.translation());
}

/// the poses of a ring of `count` nodes: each is the one before it moved by `step`
std::vector<Transform3D<double>> ring(const size_t count, const Transform3D<double>& step)
{
    std::vector<Transform3D<double>> poses{Transform3D<double>{}};
    for (size_t k = 1; k < count; ++k) { poses.push_back(poses.back() * step); }
    return poses;
}

} // namespace

TEST(LogRotationTest, InvertsTheAxisAngleRotation)
{
    std::mt19937 generator{4u};
    std::uniform_real_distribution<double> component{-1.0, 1.0};
    std::uniform_real_distribution<double> angle{0.0005, 3.0};
    for (int i = 0; i < 200; ++i)
    {
        const auto axis = vec(component(generator), component(generator), component(generator));
        const double theta = angle(generator);
        const auto rotation = Transform3D<double>::fromAxisAngle(axis, theta).rotation();

        const auto turn = logRotation(rotation);

        EXPECT_NEAR(linalg::norm(turn), theta, 1e-6) << "angle, case " << i;
        const auto unit = axis / linalg::norm(axis);
        for (size_t k = 0; k < 3; ++k) { EXPECT_NEAR(turn[k], unit[k] * theta, 1e-6) << "case " << i << " component " << k; }
    }
}

TEST(LogRotationTest, IdentityIsZeroAndSmallAnglesAreAccurate)
{
    const auto zero = logRotation(Transform3D<double>{}.rotation());
    EXPECT_EQ(linalg::norm(zero), 0.0);

    const auto tiny = Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), 1e-9).rotation();
    EXPECT_NEAR(logRotation(tiny)[1], 1e-9, 1e-12);
}

TEST(LogRotationTest, HalfATurnIsFoundWithTheRightAxis)
{
    const auto half = Transform3D<double>::fromAxisAngle(vec(0.0, 0.0, 1.0), Pi).rotation();

    const auto turn = logRotation(half);

    EXPECT_NEAR(linalg::norm(turn), Pi, 1e-6);
    EXPECT_NEAR(std::abs(turn[2]), Pi, 1e-6);
    EXPECT_NEAR(turn[0], 0.0, 1e-6);
}

TEST(PoseGraphTest, EmptyAndSingleNodeGraphsDoNothing)
{
    PoseGraph graph;
    EXPECT_TRUE(graph.optimise().converged);
    graph.addNode(stepOf(10.0, 0.5));
    const auto result = graph.optimise();
    EXPECT_TRUE(result.converged);
    EXPECT_EQ(result.iterations, 0u);
    EXPECT_NEAR(graph.poses()[0].translation()[2], 0.5, 1e-12);
}

TEST(PoseGraphTest, InvalidEdgesAreRefused)
{
    PoseGraph graph;
    graph.addNode({});
    graph.addNode({});

    EXPECT_THROW(graph.addEdge({0, 5, {}, 0.01, 0.01}), std::out_of_range);
    EXPECT_THROW(graph.addEdge({0, 0, {}, 0.01, 0.01}), std::invalid_argument);
    EXPECT_THROW(graph.addEdge({0, 1, {}, 0.0, 0.01}), std::invalid_argument);
    EXPECT_THROW(graph.addEdge({0, 1, {}, 0.01, -1.0}), std::invalid_argument);
    EXPECT_NO_THROW(graph.addEdge({0, 1, {}, 0.01, 0.01}));
    EXPECT_EQ(graph.edgeCount(), 1u);
}

TEST(PoseGraphTest, ConsistentGraphHasNoCostAndStaysWhereItIs)
{
    const auto step = stepOf(15.0, 0.3);
    const auto poses = ring(12, step);
    PoseGraph graph;
    for (const auto& pose : poses) { graph.addNode(pose); }
    for (size_t k = 0; k + 1 < poses.size(); ++k) { graph.addEdge({k, k + 1, step, 0.005, 0.005}); }

    EXPECT_NEAR(graph.cost(), 0.0, 1e-18);
    const auto result = graph.optimise();

    EXPECT_NEAR(result.finalCost, 0.0, 1e-18);
    for (size_t k = 0; k < poses.size(); ++k) { EXPECT_LT(translationDifference(graph.poses()[k], poses[k]), 1e-12); }
}

TEST(PoseGraphTest, ErrorOfAnEdgeIsTheDisagreementInUnitsOfItsStandardDeviation)
{
    PoseGraph graph;
    graph.addNode({});
    graph.addNode(Transform3D<double>::fromTranslation(vec(0.0, 0.0, 1.02)));
    const PoseGraphEdge edge{0, 1, Transform3D<double>::fromTranslation(vec(0.0, 0.0, 1.0)), 0.01, 0.02};
    graph.addEdge(edge);

    const auto e = graph.error(edge);

    EXPECT_NEAR(e[5], 2.0, 1e-9) << "2 cm off with a standard deviation of 1 cm";
    EXPECT_NEAR(e[3], 0.0, 1e-9);
    EXPECT_NEAR(e[0] + e[1] + e[2], 0.0, 1e-9);
    EXPECT_NEAR(graph.cost(), 4.0, 1e-9);
}

TEST(PoseGraphTest, TheFirstNodeIsNeverMoved)
{
    const auto step = stepOf(15.0, 0.3);
    auto poses = ring(24, step);
    PoseGraph graph;
    for (const auto& pose : poses) { graph.addNode(pose); }
    for (size_t k = 0; k + 1 < poses.size(); ++k) { graph.addEdge({k, k + 1, stepOf(15.6, 0.31), 0.01, 0.01}); }
    graph.addEdge({poses.size() - 1, 0, step, 0.02, 0.02});

    graph.optimise();

    EXPECT_EQ(translationDifference(graph.poses()[0], poses[0]), 0.0);
    EXPECT_EQ(rotationDifference(graph.poses()[0], poses[0]), 0.0);
}

TEST(PoseGraphTest, LoopEdgeClosesARingWhichHasDrifted)
{
    // a ring of 24 steps of 15 degrees and 0.3 m: closes exactly after 24 steps. The measured motions have a bias (a
    // little too much turn and too long a step), so the chain integrated from them does not close, and the one loop edge
    // knows the truth.
    const auto biased = stepOf(15.4, 0.312);
    constexpr size_t count = 25;   // node 24 is where node 0 is, again
    const auto drifted = ring(count, biased);
    PoseGraph graph;
    for (const auto& pose : drifted) { graph.addNode(pose); }
    for (size_t k = 0; k + 1 < count; ++k) { graph.addEdge({k, k + 1, biased, 0.01, 0.005}); }
    graph.addEdge({count - 1, 0, Transform3D<double>{}.inverse(), 0.005, 0.002});   // the last node is the first: no motion between them
    const double before = translationDifference(graph.poses()[count - 1], graph.poses()[0]);
    ASSERT_GT(before, 0.15) << "the chain really has drifted";

    const auto result = graph.optimise();

    const double after = translationDifference(graph.poses()[count - 1], graph.poses()[0]);
    EXPECT_LT(after, 0.01) << "the ring is closed";
    EXPECT_LT(rotationDifference(graph.poses()[count - 1], graph.poses()[0]), 0.01);
    EXPECT_LT(result.finalCost, 0.2 * result.initialCost);
    EXPECT_GT(result.iterations, 0u);
    // the error was shared along the chain, not put into one step: the steps are still alike
    double largest = 0.0, smallest = 1e9;
    for (size_t k = 0; k + 1 < count; ++k)
    {
        const double length = translationDifference(graph.poses()[k], graph.poses()[k + 1]);
        largest = std::max(largest, length);
        smallest = std::min(smallest, length);
    }
    EXPECT_LT(largest - smallest, 0.02);
}

TEST(PoseGraphTest, RingIsRecoveredCloseToTheTruthWhenTheNoiseIsOnlyBias)
{
    // the same ring, but now the bias is the drift and the loop edge is exact: the closed solution is the truth bent a
    // little; the poses should be within a few centimetres of it
    const auto truth = stepOf(15.0, 0.3);
    const auto biased = stepOf(15.3, 0.306);
    constexpr size_t count = 25;
    const auto truePoses = ring(count, truth);
    PoseGraph graph;
    for (const auto& pose : ring(count, biased)) { graph.addNode(pose); }
    for (size_t k = 0; k + 1 < count; ++k) { graph.addEdge({k, k + 1, biased, 0.01, 0.005}); }
    graph.addEdge({count - 1, 0, truePoses[0].inverse() * truePoses[count - 1], 0.001, 0.001});   // the exact relative pose of the loop

    graph.optimise();

    double worst = 0.0;
    for (size_t k = 0; k < count; ++k) { worst = std::max(worst, translationDifference(graph.poses()[k], truePoses[k])); }
    EXPECT_LT(worst, 0.12);
    EXPECT_LT(translationDifference(graph.poses()[count - 1], truePoses[count - 1]), 0.01);
}

TEST(PoseGraphTest, ClosesALoopInThreeDimensions)
{
    // a ring which also climbs and tilts: a helix of 20 steps, the last node back at the first
    constexpr size_t count = 21;
    const auto biased = stepOf(18.5, 0.31, 0.4);
    PoseGraph graph;
    for (const auto& pose : ring(count, biased)) { graph.addNode(pose); }
    for (size_t k = 0; k + 1 < count; ++k) { graph.addEdge({k, k + 1, biased, 0.01, 0.005}); }
    graph.addEdge({count - 1, 0, Transform3D<double>{}, 0.003, 0.002});   // the sensor is where it started

    graph.optimise();

    EXPECT_LT(translationDifference(graph.poses()[count - 1], graph.poses()[0]), 0.02);
    EXPECT_LT(rotationDifference(graph.poses()[count - 1], graph.poses()[0]), 0.02);
}

TEST(PoseGraphTest, EdgesAreWeightedByTheirStandardDeviations)
{
    // two measurements of the same relative pose which disagree: 1.0 m (sigma 1 cm) and 1.1 m (sigma 10 cm)
    PoseGraph graph;
    graph.addNode({});
    graph.addNode(Transform3D<double>::fromTranslation(vec(0.0, 0.0, 1.05)));
    graph.addEdge({0, 1, Transform3D<double>::fromTranslation(vec(0.0, 0.0, 1.0)), 0.01, 0.01});
    graph.addEdge({0, 1, Transform3D<double>::fromTranslation(vec(0.0, 0.0, 1.1)), 0.1, 0.01});

    graph.optimise();

    // the weighted mean: (1.0 / 0.01^2 + 1.1 / 0.1^2) / (1 / 0.01^2 + 1 / 0.1^2) = 1.00099
    EXPECT_NEAR(graph.poses()[1].translation()[2], 1.000990099, 1e-5);
}

TEST(PoseGraphTest, TurnedMeasurementsAreFollowed)
{
    PoseGraph graph;
    graph.addNode({});
    graph.addNode({});   // wrong: both at the origin
    const auto measured = Transform3D<double>::fromTranslation(vec(0.5, 0.2, 1.0))
                          * Transform3D<double>::fromAxisAngle(vec(0.0, 1.0, 0.0), 40.0 * Pi / 180.0);
    graph.addEdge({0, 1, measured, 0.01, 0.01});

    const auto result = graph.optimise();

    EXPECT_TRUE(result.converged);
    EXPECT_LT(translationDifference(graph.poses()[1], measured), 1e-6);
    EXPECT_LT(rotationDifference(graph.poses()[1], measured), 1e-6);
}

TEST(PoseGraphTest, CostNeverGoesUp)
{
    std::mt19937 generator{9u};
    std::normal_distribution<double> noise{0.0, 0.02};
    PoseGraph graph;
    constexpr size_t count = 15;
    for (size_t k = 0; k < count; ++k)
    {
        graph.addNode(Transform3D<double>::fromTranslation(vec(0.1 * static_cast<double>(k) + noise(generator), noise(generator), noise(generator))));
    }
    for (size_t k = 0; k + 1 < count; ++k) { graph.addEdge({k, k + 1, Transform3D<double>::fromTranslation(vec(0.1, 0.0, 0.0)), 0.01, 0.01}); }
    graph.addEdge({0, count - 1, Transform3D<double>::fromTranslation(vec(1.4, 0.0, 0.0)), 0.01, 0.01});

    const auto result = graph.optimise();

    EXPECT_LE(result.finalCost, result.initialCost);
    EXPECT_NEAR(result.finalCost, graph.cost(), 1e-9);
}

} // namespace lidar_viewer::tests::units
