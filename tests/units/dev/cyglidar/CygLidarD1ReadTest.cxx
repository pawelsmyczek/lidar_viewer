#include "../FakeLidarStream.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/DepthImageDecoder.h"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::io;
using namespace lidar_viewer::dev::cyglidar;
using namespace std::chrono_literals;

TEST(CygLidarD1ReadTest, Read3dReturnsTheFrameAndItsDecodedImage)
{
    FakeLidar fake;
    Frame3D::Payload payload{};
    payload[1] = 0x5Du;     // the datasheet example: 0x5DC, 0x7D0
    payload[2] = 0xC7u;
    payload[3] = 0xD0u;
    fake.stream->appendFrame(Frame3D{payload});
    CygLidarD1 lidar{*fake.ioStream};

    const auto before = Clock::now();
    const auto result = lidar.read3d();
    const auto after = Clock::now();

    ASSERT_TRUE(result.ok());
    EXPECT_EQ(result.value().image[0], 0x5DCu);
    EXPECT_EQ(result.value().image[1], 0x7D0u);
    EXPECT_EQ(result.value().frame.payload()->at(1), 0x5Du);
    EXPECT_LE(before, result.value().frame.timestamp());
    EXPECT_LE(result.value().frame.timestamp(), after);
}

TEST(CygLidarD1ReadTest, Read2dReturnsTheFrameAndItsDecodedImage)
{
    FakeLidar fake;
    Frame2D::Payload payload{};
    payload[1] = 0x34u;     // low byte first, then the byte with the high nibble
    payload[2] = 0x02u;
    fake.stream->appendFrame(Frame2D{payload});
    CygLidarD1 lidar{*fake.ioStream};

    const auto result = lidar.read2d();

    ASSERT_TRUE(result.ok());
    EXPECT_EQ(result.value().image[0], 0x234u);
}

TEST(CygLidarD1ReadTest, TheTimestampOfAFrameIsTheTimeItsHeaderArrived)
{
    FakeLidar fake;
    fake.stream->appendFrame(Frame3D{});
    fake.stream->appendFrame(Frame2D{});
    Timestamp afterTheHeader{};
    fake.stream->hook = [&](size_t index)
    {
        if (index == 1)   // the read of the length of the 3D frame: the header is in
        {
            afterTheHeader = Clock::now();
        }
        if (index == 2)   // the payload of the 3D frame: a slow transfer
        {
            std::this_thread::sleep_for(20ms);
        }
    };
    CygLidarD1 lidar{*fake.ioStream};

    const auto result3d = lidar.read3d();
    const auto endOfTheTransfer = Clock::now();
    const auto result2d = lidar.read2d();

    ASSERT_TRUE(result3d.ok());
    ASSERT_TRUE(result2d.ok());
    EXPECT_LE(result3d.value().frame.timestamp(), afterTheHeader);
    EXPECT_LT(result3d.value().frame.timestamp(), endOfTheTransfer - 15ms) << "not the end of the transfer";
    EXPECT_GE(result2d.value().frame.timestamp(), endOfTheTransfer);
}

TEST(CygLidarD1ReadTest, AFrameWhichIsNotReceivedHasNoTimestampToReport)
{
    FakeLidar fake;
    fake.stream->appendBytes({0x00, 0x01, 0x02});
    fake.stream->appendFrame(Frame3D{});
    CygLidarD1 lidar{*fake.ioStream};

    EXPECT_FALSE(lidar.read3d().ok());
    const auto good = lidar.read3d();

    ASSERT_TRUE(good.ok());
    EXPECT_NE(good.value().frame.timestamp(), Timestamp{});
}

TEST(CygLidarD1ReadTest, GarbageInsteadOfAHeaderIsAnError)
{
    FakeLidar fake;
    fake.stream->appendBytes({0x00, 0x01, 0x02});
    CygLidarD1 lidar{*fake.ioStream};

    const auto result = lidar.read3d();

    ASSERT_FALSE(result.ok());
    EXPECT_EQ(result.error(), Status::BAD);
}

TEST(CygLidarD1ReadTest, FramesAreReadOneAfterAnother)
{
    FakeLidar fake;
    Frame3D::Payload first{};
    first[1] = 0x11u;
    Frame3D::Payload second{};
    second[1] = 0x22u;
    fake.stream->appendFrame(Frame3D{first});
    fake.stream->appendFrame(Frame3D{second});
    CygLidarD1 lidar{*fake.ioStream};

    const auto a = lidar.read3d();
    const auto b = lidar.read3d();

    ASSERT_TRUE(a.ok());
    ASSERT_TRUE(b.ok());
    EXPECT_EQ(a.value().image[0], 0x11u << 4u);
    EXPECT_EQ(b.value().image[0], 0x22u << 4u);
    EXPECT_LT(a.value().frame.timestamp(), b.value().frame.timestamp());
}

} // namespace lidar_viewer::tests::units
