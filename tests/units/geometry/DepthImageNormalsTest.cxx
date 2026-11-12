#include "lidar_viewer/geometry/functions/DepthImageToMetricPointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/DepthFrameAttributes.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <functional>
#include <vector>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::functions::depthImageToMetricPointCloudWithNormals;
using lidar_viewer::geometry::functions::NormalParams;
using lidar_viewer::geometry::types::DepthFrameAttributes;

namespace
{

constexpr unsigned Width = 160;
constexpr unsigned Height = 60;
const DepthFrameAttributes Attributes{{Width, Height}, {50u, 2000u}, 120.f, 65.f};

/// The direction of the ray of a pixel, as the conversion computes it (stereographic lens model).
std::array<double, 3> ray(const unsigned x, const unsigned y)
{
    const double focal = (Height / 2.0) / (2.0 * std::tan(65.0 * M_PI / 720.0));
    const double u = x + 0.5 - Width / 2.0;
    const double v = Height / 2.0 - (y + 0.5);
    const double radius = std::hypot(u, v);
    if (radius < 1e-9) { return {0.0, 0.0, 1.0}; }
    const double theta = 2.0 * std::atan(radius / (2.0 * focal));
    return {std::sin(theta) * u / radius, std::sin(theta) * v / radius, std::cos(theta)};
}

/// The depth image (millimetres, radial) of the surface for which `distanceAlong(direction)` gives the
/// distance to the surface in metres along a ray, 0 where there is none.
std::vector<uint16_t> imageOf(const std::function<double(const std::array<double, 3>&)>& distanceAlong)
{
    std::vector<uint16_t> frame(Width * Height, 0u);
    for (unsigned y = 0; y < Height; ++y)
    {
        for (unsigned x = 0; x < Width; ++x)
        {
            const auto d = distanceAlong(ray(x, y));
            frame[y * Width + x] = static_cast<uint16_t>(std::lround(d * 1000.0));
        }
    }
    return frame;
}

/// distance along the ray to the plane `normal . p == offset` (normal of unit length)
std::function<double(const std::array<double, 3>&)> plane(const std::array<double, 3>& normal, const double offset)
{
    return [normal, offset](const std::array<double, 3>& direction)
    {
        const double along = normal[0] * direction[0] + normal[1] * direction[1] + normal[2] * direction[2];
        return std::abs(along) < 1e-6 ? 0.0 : offset / along;
    };
}

double dot(const lidar_viewer::linalg::Point3D<float>& a, const std::array<double, 3>& b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

double length(const lidar_viewer::linalg::Point3D<float>& a)
{
    return std::sqrt(static_cast<double>(a[0]) * a[0] + static_cast<double>(a[1]) * a[1] + static_cast<double>(a[2]) * a[2]);
}

} // namespace

TEST(DepthImageNormalsTest, NormalsAndPointsHaveTheSameSizeAndOrder)
{
    const auto frame = imageOf(plane({0.0, 0.0, 1.0}, 0.8));

    const auto result = depthImageToMetricPointCloudWithNormals(frame, Attributes);

    // the pixels at the corners of the image see the wall farther than the valid depth range: they are left out
    size_t valid = 0;
    for (const auto value : frame) { valid += (value >= 50u && value <= 2000u) ? 1u : 0u; }
    EXPECT_GT(valid, 0u);
    EXPECT_LT(valid, frame.size());
    EXPECT_EQ(result.points.size(), valid);
    EXPECT_EQ(result.normals.size(), result.points.size());
}

TEST(DepthImageNormalsTest, WallFacingTheSensorHasNormalsPointingBackAtIt)
{
    const auto frame = imageOf(plane({0.0, 0.0, 1.0}, 0.8));

    const auto result = depthImageToMetricPointCloudWithNormals(frame, Attributes);

    size_t withNormal = 0;
    for (size_t i = 0; i < result.points.size(); ++i)
    {
        if (length(result.normals[i]) == 0.0) { continue; }
        ++withNormal;
        EXPECT_NEAR(length(result.normals[i]), 1.0, 1e-4) << "unit length, point " << i;
        EXPECT_GT(dot(result.normals[i], {0.0, 0.0, -1.0}), 0.99) << "point " << i;
    }
    EXPECT_GT(withNormal, result.points.size() * 9 / 10) << "nearly every pixel of a flat wall has a normal";
}

TEST(DepthImageNormalsTest, TiltedWallHasTheNormalOfThePlane)
{
    // the plane  n . p = 0.9  with n tilted by 30 degrees about the vertical axis
    const std::array<double, 3> normal{std::sin(M_PI / 6.0), 0.0, std::cos(M_PI / 6.0)};
    const auto frame = imageOf(plane(normal, 0.9));

    const auto result = depthImageToMetricPointCloudWithNormals(frame, Attributes);

    size_t checked = 0;
    for (size_t i = 0; i < result.points.size(); ++i)
    {
        if (length(result.normals[i]) == 0.0) { continue; }
        ++checked;
        EXPECT_GT(dot(result.normals[i], {-normal[0], -normal[1], -normal[2]}), 0.98) << "point " << i;
    }
    EXPECT_GT(checked, result.points.size() / 2);
}

TEST(DepthImageNormalsTest, NormalsPointToTheSideOfTheSensorWhateverTheSignOfThePlaneNormal)
{
    // the same wall described with the opposite normal and offset
    const auto frameA = imageOf(plane({0.0, 0.0, 1.0}, 0.8));
    const auto frameB = imageOf(plane({0.0, 0.0, -1.0}, -0.8));

    const auto a = depthImageToMetricPointCloudWithNormals(frameA, Attributes);
    const auto b = depthImageToMetricPointCloudWithNormals(frameB, Attributes);

    ASSERT_EQ(a.normals.size(), b.normals.size());
    for (size_t i = 0; i < a.normals.size(); i += 97)
    {
        EXPECT_NEAR(a.normals[i][2], b.normals[i][2], 1e-4);
    }
}

TEST(DepthImageNormalsTest, TwoWallsOfACornerKeepTheirOwnNormals)
{
    // a wall facing the sensor at 0.9 m for x < 0.3 m, and a wall at x = 0.3 m coming towards the sensor
    const auto frame = imageOf([](const std::array<double, 3>& direction)
    {
        const double toFront = direction[2] > 1e-6 ? 0.9 / direction[2] : 1e9;
        if (direction[0] * toFront <= 0.3)
        {
            return toFront;
        }
        return direction[0] > 1e-6 ? 0.3 / direction[0] : 0.0;
    });

    const auto result = depthImageToMetricPointCloudWithNormals(frame, Attributes);

    size_t front = 0, side = 0, mixed = 0;
    for (size_t i = 0; i < result.points.size(); ++i)
    {
        if (length(result.normals[i]) == 0.0) { continue; }
        const double toFront = dot(result.normals[i], {0.0, 0.0, -1.0});
        const double toSide = dot(result.normals[i], {-1.0, 0.0, 0.0});
        if (toFront > 0.95) { ++front; }
        else if (toSide > 0.95) { ++side; }
        else { ++mixed; }
    }
    EXPECT_GT(front, 1000u);
    EXPECT_GT(side, 200u);
    EXPECT_LT(mixed, (front + side) / 10) << "the pixels at the edge have no normal or one of the two walls, not a mix";
}

TEST(DepthImageNormalsTest, IsolatedPixelsAndTinyPatchesGetNoNormal)
{
    std::vector<uint16_t> frame(Width * Height, 0u);   // everything invalid, except two pixels
    frame[30 * Width + 80] = 800u;
    frame[30 * Width + 90] = 800u;

    const auto result = depthImageToMetricPointCloudWithNormals(frame, Attributes);

    ASSERT_EQ(result.points.size(), 2u);
    EXPECT_EQ(length(result.normals[0]), 0.0f);
    EXPECT_EQ(length(result.normals[1]), 0.0f);
}

TEST(DepthImageNormalsTest, EmptyFrameGivesEmptyResult)
{
    const std::vector<uint16_t> frame;

    const auto result = depthImageToMetricPointCloudWithNormals(frame, Attributes);

    EXPECT_TRUE(result.points.empty());
    EXPECT_TRUE(result.normals.empty());
}

TEST(DepthImageNormalsTest, PointsAreTheSameAsWithoutNormals)
{
    const auto frame = imageOf(plane({0.0, 0.0, 1.0}, 0.8));

    const auto withNormals = depthImageToMetricPointCloudWithNormals(frame, Attributes);
    const auto plain = lidar_viewer::geometry::functions::depthImageToMetricPointCloud(frame, Attributes);

    ASSERT_EQ(withNormals.points.size(), plain.size());
    for (size_t i = 0; i < plain.size(); i += 53)
    {
        for (size_t axis = 0; axis < 3; ++axis)
        {
            EXPECT_FLOAT_EQ(withNormals.points[i][axis], plain[i][axis]) << "point " << i << " axis " << axis;
        }
    }
}

} // namespace lidar_viewer::tests::units
