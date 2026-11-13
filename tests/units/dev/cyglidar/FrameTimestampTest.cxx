#include "../FakeLidarStream.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::io;
using namespace lidar_viewer::dev::cyglidar;
using namespace std::chrono_literals;

namespace
{

using Frame3D = CygLidarD1::Frame3D;
using Frame2D = CygLidarD1::Frame2D;

/// a frame as the lidar sends it
template <typename FrameT>
FakeLidar lidarSending(const size_t frames)
{
    FakeLidar fake;
    for (size_t i = 0; i < frames; ++i)
    {
        fake.stream->appendFrame(FrameT{});
    }
    return fake;
}

} // namespace

// ------------------------------------------------------------------ Frame

TEST(FrameTimestampTest, AFrameWhichWasNotReadHasTheEpochTimestamp)
{
    EXPECT_EQ(Frame3D{}.timestamp(), Timestamp{});
    EXPECT_EQ(Frame2D{}.timestamp(), Timestamp{});
}

TEST(FrameTimestampTest, TheTimestampCanBeSet)
{
    Frame3D frame;

    frame.setTimestamp(fromNanoseconds(777));

    EXPECT_EQ(frame.timestamp(), fromNanoseconds(777));
}

TEST(FrameTimestampTest, ReadingAFrameStampsItWithTheTimeOfReception)
{
    auto fake = lidarSending<Frame3D>(1);
    Frame3D frame;

    const auto before = Clock::now();
    const auto status = read(*fake.ioStream, frame);
    const auto after = Clock::now();

    ASSERT_EQ(status, Status::OK);
    EXPECT_LE(before, frame.timestamp());
    EXPECT_LE(frame.timestamp(), after);
}

TEST(FrameTimestampTest, TheTimestampIsTakenWhenTheHeaderArrivesNotWhenTheFrameEnds)
{
    auto fake = lidarSending<Frame3D>(1);
    // the payload is the third read; make it slow like a transfer over a slow serial line
    fake.stream->hook = [](size_t index)
    {
        if (index == 2)
        {
            std::this_thread::sleep_for(40ms);
        }
    };
    Frame3D frame;

    const auto status = read(*fake.ioStream, frame);
    const auto end = Clock::now();

    ASSERT_EQ(status, Status::OK);
    EXPECT_GE(end - frame.timestamp(), 35ms) << "the stamp must not wait for the payload";
}

TEST(FrameTimestampTest, AFrameWithAWrongHeaderIsNotStamped)
{
    FakeLidar fake;
    fake.stream->appendBytes({0x00, 0x01, 0x02});   // not the header of a frame
    Frame3D frame;

    const auto status = read(*fake.ioStream, frame);

    EXPECT_EQ(status, Status::BAD);
    EXPECT_EQ(frame.timestamp(), Timestamp{});
}

TEST(FrameTimestampTest, SuccessiveFramesHaveNonDecreasingTimestamps)
{
    auto fake = lidarSending<Frame3D>(3);
    Frame3D first;
    Frame3D second;
    Frame3D third;

    ASSERT_EQ(read(*fake.ioStream, first), Status::OK);
    std::this_thread::sleep_for(2ms);
    ASSERT_EQ(read(*fake.ioStream, second), Status::OK);
    std::this_thread::sleep_for(2ms);
    ASSERT_EQ(read(*fake.ioStream, third), Status::OK);

    EXPECT_LT(first.timestamp(), second.timestamp());
    EXPECT_LT(second.timestamp(), third.timestamp());
    EXPECT_GE(third.timestamp() - first.timestamp(), 4ms);
}

TEST(FrameTimestampTest, CopyConstructingAFrameCopiesItsTimestamp)
{
    Frame3D frame;
    frame.setTimestamp(fromNanoseconds(99));

    const Frame3D copy{frame};   // (Frame has no copy assignment: its header member is const)

    EXPECT_EQ(copy.timestamp(), fromNanoseconds(99));
}

TEST(FrameTimestampTest, TheTimestampIsNotPartOfTheBytesWhichAreSent)
{
    Frame3D stamped;
    stamped.setTimestamp(fromNanoseconds(123456789));
    const Frame3D unstamped;

    ASSERT_EQ(stamped.rawSize(), unstamped.rawSize());
    EXPECT_TRUE(std::equal(stamped.raw(), stamped.raw() + stamped.rawSize(), unstamped.raw()));
}

// ------------------------------------------------------------------ CygLidarD1

TEST(DeviceTimestampTest, ACloudWhichWasNotReadHasTheEpochTimestamp)
{
    FakeLidar fake;
    CygLidarD1 lidar{*fake.ioStream};
    bool called = false;

    lidar.use3dDepthImageWithTimestamp([&](const CygLidarD1::DepthImage3D&, Timestamp timestamp)
    {
        called = true;
        EXPECT_EQ(timestamp, Timestamp{});
    });

    EXPECT_TRUE(called);
}

TEST(DeviceTimestampTest, ReadingA3dFrameStampsTheCloudAndTheFrame)
{
    auto fake = lidarSending<Frame3D>(1);
    CygLidarD1 lidar{*fake.ioStream};

    const auto before = Clock::now();
    lidar.readAndParse3dFrame();
    const auto after = Clock::now();

    Timestamp ofCloud{};
    Timestamp ofFrame{};
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp timestamp) { ofCloud = timestamp; });
    lidar.use3dFrameWithTimestamp([&](const auto&, Timestamp timestamp) { ofFrame = timestamp; });
    EXPECT_LE(before, ofCloud);
    EXPECT_LE(ofCloud, after);
    EXPECT_EQ(ofCloud, ofFrame);
}

TEST(DeviceTimestampTest, ReadingA2dFrameStampsTheCloudAndTheFrame)
{
    auto fake = lidarSending<Frame2D>(1);
    CygLidarD1 lidar{*fake.ioStream};

    const auto before = Clock::now();
    lidar.readAndParse2dFrame();
    const auto after = Clock::now();

    Timestamp ofCloud{};
    Timestamp ofFrame{};
    lidar.use2dDepthImageWithTimestamp([&](const auto&, Timestamp timestamp) { ofCloud = timestamp; });
    lidar.use2dFrameWithTimestamp([&](const auto&, Timestamp timestamp) { ofFrame = timestamp; });
    EXPECT_LE(before, ofCloud);
    EXPECT_LE(ofCloud, after);
    EXPECT_EQ(ofCloud, ofFrame);
}

TEST(DeviceTimestampTest, EachNewFrameGetsALaterTimestamp)
{
    auto fake = lidarSending<Frame3D>(2);
    CygLidarD1 lidar{*fake.ioStream};
    Timestamp first{};
    Timestamp second{};

    lidar.readAndParse3dFrame();
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp timestamp) { first = timestamp; });
    std::this_thread::sleep_for(3ms);
    lidar.readAndParse3dFrame();
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp timestamp) { second = timestamp; });

    EXPECT_LT(first, second);
    EXPECT_GE(second - first, 3ms);
}

TEST(DeviceTimestampTest, AFrameWhichIsNotReceivedLeavesTheTimestampUnchanged)
{
    auto fake = lidarSending<Frame3D>(1);
    fake.stream->appendBytes({0x00, 0x01, 0x02});   // then garbage instead of a header
    CygLidarD1 lidar{*fake.ioStream};
    lidar.readAndParse3dFrame();
    Timestamp afterTheGoodFrame{};
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp timestamp) { afterTheGoodFrame = timestamp; });
    std::this_thread::sleep_for(2ms);

    lidar.readAndParse3dFrame();   // the bad one

    Timestamp afterTheBadFrame{};
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp timestamp) { afterTheBadFrame = timestamp; });
    EXPECT_NE(afterTheGoodFrame, Timestamp{});
    EXPECT_EQ(afterTheBadFrame, afterTheGoodFrame);
}

TEST(DeviceTimestampTest, AFramesTimestampIsTakenAtItsHeaderNotAtTheEndOfTheTransfer)
{
    auto fake = lidarSending<Frame3D>(1);
    fake.stream->hook = [](size_t index)
    {
        if (index == 2)
        {
            std::this_thread::sleep_for(40ms);   // a slow payload
        }
    };
    CygLidarD1 lidar{*fake.ioStream};

    lidar.readAndParse3dFrame();
    const auto end = Clock::now();

    Timestamp timestamp{};
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp t) { timestamp = t; });
    EXPECT_GE(end - timestamp, 35ms);
}

TEST(DeviceTimestampTest, ATimestampSourceDecidesTheTimestamp)
{
    auto fake = lidarSending<Frame3D>(1);
    CygLidarD1 lidar{*fake.ioStream};
    Timestamp received{};
    lidar.setTimestampSource([&received](Timestamp r)
    {
        received = r;
        return fromNanoseconds(42'000'000'000);
    });

    const auto before = Clock::now();
    lidar.readAndParse3dFrame();
    const auto after = Clock::now();

    Timestamp timestamp{};
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp t) { timestamp = t; });
    EXPECT_EQ(timestamp, fromNanoseconds(42'000'000'000));
    EXPECT_LE(before, received) << "the source gets the time of reception";
    EXPECT_LE(received, after);
}

TEST(DeviceTimestampTest, TheTimestampSourceAlsoServesThe2dFrames)
{
    auto fake = lidarSending<Frame2D>(1);
    CygLidarD1 lidar{*fake.ioStream};
    lidar.setTimestampSource([](Timestamp) { return fromNanoseconds(7); });

    lidar.readAndParse2dFrame();

    Timestamp timestamp{};
    lidar.use2dDepthImageWithTimestamp([&](const auto&, Timestamp t) { timestamp = t; });
    EXPECT_EQ(timestamp, fromNanoseconds(7));
}

TEST(DeviceTimestampTest, AnEmptyTimestampSourceRestoresTheTimeOfReception)
{
    auto fake = lidarSending<Frame3D>(2);
    CygLidarD1 lidar{*fake.ioStream};
    lidar.setTimestampSource([](Timestamp) { return fromNanoseconds(1); });
    lidar.readAndParse3dFrame();

    lidar.setTimestampSource({});
    const auto before = Clock::now();
    lidar.readAndParse3dFrame();

    Timestamp timestamp{};
    lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp t) { timestamp = t; });
    EXPECT_LE(before, timestamp);
}

TEST(DeviceTimestampTest, TheSourceIsNotCalledForFramesWhichWereNotReceived)
{
    FakeLidar fake;
    fake.stream->appendBytes({0x00, 0x01, 0x02});
    CygLidarD1 lidar{*fake.ioStream};
    int calls = 0;
    lidar.setTimestampSource([&calls](Timestamp r) { ++calls; return r; });

    lidar.readAndParse3dFrame();

    EXPECT_EQ(calls, 0);
}

TEST(DeviceTimestampTest, TheFrameKeepsTheTimeOfReceptionWhileTheDeviceReportsTheSourcesTimestamp)
{
    auto fake = lidarSending<Frame3D>(1);
    CygLidarD1 lidar{*fake.ioStream};
    lidar.setTimestampSource([](Timestamp) { return fromNanoseconds(5); });
    const auto before = Clock::now();

    lidar.readAndParse3dFrame();

    Timestamp frameOwn{};
    lidar.use3dFrame([&](const auto& frame) { frameOwn = frame.timestamp(); });
    EXPECT_LE(before, frameOwn);   // the frame's own stamp is the real reception time
    Timestamp reported{};
    lidar.use3dFrameWithTimestamp([&](const auto&, Timestamp t) { reported = t; });
    EXPECT_EQ(reported, fromNanoseconds(5));
}

TEST(DeviceTimestampTest, EmptyTimedAccessorsAreIgnored)
{
    FakeLidar fake;
    CygLidarD1 lidar{*fake.ioStream};

    EXPECT_NO_THROW(lidar.use3dDepthImageWithTimestamp({}));
    EXPECT_NO_THROW(lidar.use2dDepthImageWithTimestamp({}));
    EXPECT_NO_THROW(lidar.use3dFrameWithTimestamp({}));
    EXPECT_NO_THROW(lidar.use2dFrameWithTimestamp({}));
}

} // namespace lidar_viewer::tests::units
