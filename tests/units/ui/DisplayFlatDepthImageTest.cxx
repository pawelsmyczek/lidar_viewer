#include "lidar_viewer/dev/cyglidar/sinks/Sinks.h"
#include "lidar_viewer/ui/display/DisplayFlatDepthImage.h"

#include <gtest/gtest.h>
#include <gmock/gmock.h>

using ::testing::Return;
using ::testing::Invoke;

namespace lidar_viewer::tests::units
{

struct MockDrawPoint
{
    MockDrawPoint() = default;

    MOCK_METHOD(void, operatorCall, (const linalg::Point3D<float>&, (const std::array<uint8_t, 3>&)), (const));

    void operator()(const linalg::Point3D<float>& point, const std::array<uint8_t, 3>& color) const
    {
        operatorCall(point, color);
    }
};

namespace
{

/// the latest image sink after it was given one image whose every pixel is `depth`
void giveImage(dev::cyglidar::LatestImage3D& latest, const uint16_t depth)
{
    dev::cyglidar::DepthImage3D image{};
    image.fill(depth);
    latest.consume(dev::cyglidar::Frame3D{}, image, dev::io::fromNanoseconds(1));
}

} // namespace

TEST(DisplayFlatDepthImageTest, ReturnsFalseIfThereIsNoImageSource)
{
    MockDrawPoint drawPoint{};
    const dev::cyglidar::LatestImage3D* none = nullptr;
    EXPECT_FALSE(ui::displayFlatDepthImage(none, geometry::types::ScreenRangeGl{}, std::cref(drawPoint)));
}

TEST(DisplayFlatDepthImageTest, ProcessesValidPointCloud)
{
    using ::testing::_;
    dev::cyglidar::LatestImage3D latest;
    MockDrawPoint drawPoint;
    giveImage(latest, 1000);   // valid depth points

    EXPECT_CALL(drawPoint, operatorCall(_, _)).Times(::testing::AtLeast(1));

    EXPECT_TRUE(ui::displayFlatDepthImage(&latest, geometry::types::ScreenRangeGl{}, std::cref(drawPoint)));
}

TEST(DisplayFlatDepthImageTest, SkipsInvalidDepthValues)
{
    using ::testing::_;
    dev::cyglidar::LatestImage3D latest;
    MockDrawPoint drawPoint;
    giveImage(latest, 5000);   // out of range depth points

    EXPECT_CALL(drawPoint, operatorCall(_, _)).Times(0); // No calls expected

    EXPECT_TRUE(ui::displayFlatDepthImage(&latest, geometry::types::ScreenRangeGl{}, std::cref(drawPoint)));
}

TEST(DisplayFlatDepthImageTest, DrawsNothingBeforeTheFirstFrameArrived)
{
    using ::testing::_;
    dev::cyglidar::LatestImage3D latest;   // an empty image: every depth is 0, below the range
    MockDrawPoint drawPoint;

    EXPECT_CALL(drawPoint, operatorCall(_, _)).Times(0);

    EXPECT_TRUE(ui::displayFlatDepthImage(&latest, geometry::types::ScreenRangeGl{}, std::cref(drawPoint)));
}
} // namespace lidar_viewer::tests::units
