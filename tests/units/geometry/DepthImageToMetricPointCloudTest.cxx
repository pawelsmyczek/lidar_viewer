#include "lidar_viewer/geometry/functions/DepthImageToMetricPointCloud.h"
#include "lidar_viewer/geometry/types/DepthFrameAttributes.h"
#include "lidar_viewer/geometry/types/MetricScreenRanges.h"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

namespace lidar_viewer::tests::units
{

using lidar_viewer::geometry::functions::depthImageToMetricPointCloud;
using lidar_viewer::geometry::types::DepthFrameAttributes;
using lidar_viewer::geometry::types::MetricScreenRanges;

namespace
{

constexpr unsigned Width = 160;
constexpr unsigned Height = 60;
constexpr double Pi = 3.14159265358979323846;

// 65 degrees vertical field of view; the principal point in the middle of the pixel (80, 30) so that this pixel
// lies on the optical axis. The lens is a stereographic fisheye: a pixel `r` away from the principal point looks at
// theta = 2 * atan(r / (2 * f)), f being the focal length in pixels: from the vertical field of view the top and
// bottom rows (30 pixels away) look at half of it, and the horizontal one is f times horizontalFocalScale.
constexpr double FieldOfViewY = 65.0;
const DepthFrameAttributes Attributes{{Width, Height}, {51u, 3000u}, 120.f, static_cast<float>(FieldOfViewY),
                                      80.5f, 30.5f};

double focalY(const double fieldOfViewY = FieldOfViewY)
{
    return 30.0 / (2.0 * std::tan(fieldOfViewY * Pi / 720.0));
}

/// angle from the optical axis of a pixel `pixels` away from the principal point, radians
double angleOf(const double pixels, const double focal)
{
    return 2.0 * std::atan(pixels / (2.0 * focal));
}

using Image = std::array<uint16_t, Width * Height>;

Image emptyImage()
{
    Image image{};   // zero depth: below the valid range
    return image;
}

double norm(const lidar_viewer::linalg::Point3D<float>& p)
{
    return std::sqrt(static_cast<double>(p[0]) * p[0] + static_cast<double>(p[1]) * p[1] + static_cast<double>(p[2]) * p[2]);
}

} // namespace

TEST(MetricScreenRangesTest, TheRangesAreCenteredAndTheDepthRangeIsInMetres)
{
    const MetricScreenRanges ranges{{51u, 3000u}};

    EXPECT_FLOAT_EQ(ranges.fullRangeX().first, -0.5f);
    EXPECT_FLOAT_EQ(ranges.fullRangeX().second, 0.5f);
    EXPECT_FLOAT_EQ(ranges.fullRangeY().first, 0.5f);    // y runs up the image: the first row is the top
    EXPECT_FLOAT_EQ(ranges.fullRangeY().second, -0.5f);
    EXPECT_FLOAT_EQ(ranges.fullRangeZ().first, 0.051f);
    EXPECT_FLOAT_EQ(ranges.fullRangeZ().second, 3.0f);
}

TEST(DepthImageToMetricPointCloudTest, AnEmptyImageGivesAnEmptyCloud)
{
    EXPECT_TRUE(depthImageToMetricPointCloud(emptyImage(), Attributes).empty());
    EXPECT_TRUE(depthImageToMetricPointCloud(std::vector<uint16_t>{}, Attributes).empty());
}

TEST(DepthImageToMetricPointCloudTest, ThePixelOfThePrincipalPointLiesOnTheForwardAxisAtItsDepthInMetres)
{
    auto image = emptyImage();
    image[(Height / 2) * Width + Width / 2] = 1000;   // 1 m

    const auto cloud = depthImageToMetricPointCloud(image, Attributes);

    ASSERT_EQ(cloud.size(), 1u);
    EXPECT_NEAR(cloud[0][0], 0.0f, 1e-6f);
    EXPECT_NEAR(cloud[0][1], 0.0f, 1e-6f);
    EXPECT_NEAR(cloud[0][2], 1.0f, 1e-6f);
}

TEST(DepthImageToMetricPointCloudTest, TheDistanceFromTheSensorIsTheDepthWhateverThePixel)
{
    Image image;
    image.fill(2000);   // 2 m everywhere

    const auto cloud = depthImageToMetricPointCloud(image, Attributes);

    ASSERT_EQ(cloud.size(), image.size());
    for (const auto& p : cloud)
    {
        EXPECT_NEAR(norm(p), 2.0, 1e-5);
    }
}

TEST(DepthImageToMetricPointCloudTest, ThePixelsAreSpreadOverTheFieldOfViewByTheStereographicModel)
{
    auto image = emptyImage();
    image[(Height / 2) * Width + 0] = 1000;                 // left edge, the row of the principal point
    image[(Height / 2) * Width + Width / 2] = 1000;         // the principal point
    image[0 * Width + Width / 2] = 1000;                    // top row, the column of the principal point

    const auto cloud = depthImageToMetricPointCloud(image, Attributes);

    ASSERT_EQ(cloud.size(), 3u);
    // the order of the points is the order of the pixels: top row first
    const auto& top = cloud[0];
    const auto& left = cloud[1];
    const double leftAngle = angleOf(80.0, focalY());
    EXPECT_NEAR(left[0], -std::sin(leftAngle), 1e-5);
    EXPECT_NEAR(left[1], 0.0, 1e-6);
    EXPECT_NEAR(left[2], std::cos(leftAngle), 1e-5);
    // the top row looks at half of the vertical field of view
    EXPECT_NEAR(top[0], 0.0, 1e-6);
    EXPECT_NEAR(top[1], std::sin(FieldOfViewY / 2.0 * Pi / 180.0), 1e-5);
    EXPECT_NEAR(top[2], std::cos(FieldOfViewY / 2.0 * Pi / 180.0), 1e-5);
    EXPECT_GT(top[1], 0.0f) << "y runs upwards";
    EXPECT_LT(left[0], 0.0f) << "x runs to the right";
}

TEST(DepthImageToMetricPointCloudTest, OnlyDepthsInTheValidRangeAreKept)
{
    auto image = emptyImage();
    image[0] = 50;      // just below
    image[1] = 51;      // the lowest valid
    image[2] = 3000;    // the highest valid
    image[3] = 3001;    // just above
    image[4] = 4083;    // an error code of the sensor

    const auto cloud = depthImageToMetricPointCloud(image, Attributes);

    ASSERT_EQ(cloud.size(), 2u);
    EXPECT_NEAR(norm(cloud[0]), 0.051, 1e-5);
    EXPECT_NEAR(norm(cloud[1]), 3.0, 1e-4);
}

TEST(DepthImageToMetricPointCloudTest, TwoPixelsOfTheSameDepthAreAChordOfTheAngleBetweenThem)
{
    // the principal point and the pixel 16 pixels to the right of it, both 1 m away
    auto image = emptyImage();
    image[(Height / 2) * Width + Width / 2] = 1000;
    image[(Height / 2) * Width + Width / 2 + 16] = 1000;

    const auto cloud = depthImageToMetricPointCloud(image, Attributes);

    ASSERT_EQ(cloud.size(), 2u);
    const double angle = angleOf(16.0, focalY());
    const double distance = std::sqrt(std::pow(cloud[0][0] - cloud[1][0], 2.0) + std::pow(cloud[0][2] - cloud[1][2], 2.0));
    EXPECT_NEAR(distance, 2.0 * std::sin(angle / 2.0), 1e-5);   // a chord on the unit circle
}

TEST(DepthImageToMetricPointCloudTest, TheVerticalFieldOfViewScalesTheAnglesNotTheDepth)
{
    auto image = emptyImage();
    image[(Height / 2) * Width + 0] = 1000;
    const DepthFrameAttributes wider{{Width, Height}, {51u, 3000u}, 120.f, 90.f, 80.5f, 30.5f};

    const auto narrow = depthImageToMetricPointCloud(image, Attributes);
    const auto wide = depthImageToMetricPointCloud(image, wider);

    EXPECT_NEAR(narrow[0][0], -std::sin(angleOf(80.0, focalY(FieldOfViewY))), 1e-5);
    EXPECT_NEAR(wide[0][0], -std::sin(angleOf(80.0, focalY(90.0))), 1e-5);
    EXPECT_LT(wide[0][0], narrow[0][0]) << "a shorter focal length: the same pixel looks further off the axis";
    EXPECT_NEAR(norm(narrow[0]), norm(wide[0]), 1e-5);
}

TEST(DepthImageToMetricPointCloudTest, TheHorizontalFocalScaleStretchesTheHorizontalAnglesOnly)
{
    auto image = emptyImage();
    image[(Height / 2) * Width + 0] = 1000;   // left edge, the row of the principal point
    image[0 * Width + Width / 2] = 1000;      // top row, the column of the principal point
    const DepthFrameAttributes longer{{Width, Height}, {51u, 3000u}, 120.f, static_cast<float>(FieldOfViewY),
                                      80.5f, 30.5f, 1.f, {0u, ~0u}, 1.25f};

    const auto same = depthImageToMetricPointCloud(image, Attributes);
    const auto scaled = depthImageToMetricPointCloud(image, longer);

    ASSERT_EQ(scaled.size(), 2u);
    EXPECT_NEAR(scaled[1][0], -std::sin(angleOf(80.0, 1.25 * focalY())), 1e-5);
    EXPECT_GT(scaled[1][0], same[1][0]) << "a longer horizontal focal length: closer to the axis";
    EXPECT_NEAR(scaled[0][1], same[0][1], 1e-6) << "the vertical direction is not affected";
    EXPECT_NEAR(scaled[0][2], same[0][2], 1e-6);
}

TEST(DepthFrameAttributesTest, TheHorizontalFieldOfViewFollowsFromTheFocalLengthAndTheValidColumns)
{
    const double focalX = focalY() * 1.1;
    const DepthFrameAttributes attributes{{Width, Height}, {51u, 3000u}, 120.f, static_cast<float>(FieldOfViewY),
                                          80.f, 30.f, 1.f, {20u, 139u}, 1.1f};   // 120 columns, 60 each side of the centre

    EXPECT_NEAR(attributes.focalLengthY(), focalY(), 1e-4);
    EXPECT_NEAR(attributes.focalLengthX(), focalX, 1e-4);
    EXPECT_NEAR(attributes.horizontalFieldOfView(), 2.0 * angleOf(60.0, focalX) * 180.0 / Pi, 1e-3);
}

} // namespace lidar_viewer::tests::units
