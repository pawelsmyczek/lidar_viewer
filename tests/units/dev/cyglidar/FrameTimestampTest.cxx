#include "../FakeLidarStream.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <gtest/gtest.h>

#include <chrono>
#include <thread>
#include <vector>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::io;
using namespace lidar_viewer::dev::cyglidar;
using namespace std::chrono_literals;

namespace
{

using Frame3D = dev::cyglidar::Frame3D;
using Frame2D = dev::cyglidar::Frame2D;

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

} // namespace lidar_viewer::tests::units
