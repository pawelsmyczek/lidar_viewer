#include "lidar_viewer/dev/cyglidar/DepthImageReader.h"

#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <vector>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::cyglidar;
using lidar_viewer::dev::io::Status;
using lidar_viewer::dev::io::StatusOr;
using lidar_viewer::dev::io::Timestamp;
using lidar_viewer::dev::io::fromNanoseconds;
using lidar_viewer::dev::io::toNanoseconds;
using namespace std::chrono_literals;

namespace
{

/// the lidar of the reader: what read3d() and read2d() return is set by the test
class MockDepthImageProvider
{
public:
    enum class Mode { Mode2D, Mode3D, Dual };

    MOCK_METHOD(StatusOr<DecodedFrame3D>, read3d, (), ());
    MOCK_METHOD(StatusOr<DecodedFrame2D>, read2d, (), ());
};

DecodedFrame3D decoded3d(const uint16_t pixel, const std::int64_t receivedNs)
{
    DecodedFrame3D decoded;
    decoded.image.fill(pixel);
    decoded.frame.setTimestamp(fromNanoseconds(receivedNs));
    return decoded;
}

/// remembers what it was given
template < class Sink >
class RecordingSink final : public Sink
{
public:
    using Image = typename Sink::Image;
    using Frame = typename Sink::Frame;

    struct Seen
    {
        uint16_t pixel;
        std::int64_t timestamp;
        std::int64_t frameTimestamp;
    };

    void consume(const Frame& frame, const Image& image, Timestamp timestamp) override
    {
        std::lock_guard lock{mutex};
        seen_.push_back({image.front(), toNanoseconds(timestamp), toNanoseconds(frame.timestamp())});
    }

    std::vector<Seen> seen() const
    {
        std::lock_guard lock{mutex};
        return seen_;
    }

    bool waitFor(const std::size_t count) const
    {
        const auto until = std::chrono::steady_clock::now() + 3s;
        while (std::chrono::steady_clock::now() < until)
        {
            if (seen().size() >= count)
            {
                return true;
            }
            std::this_thread::sleep_for(1ms);
        }
        return false;
    }

private:
    mutable std::mutex mutex;
    std::vector<Seen> seen_;
};

using Reader = DepthImageReader<MockDepthImageProvider>;
using Mode = MockDepthImageProvider::Mode;
using ::testing::_;
using ::testing::AtLeast;
using ::testing::DoAll;
using ::testing::Invoke;
using ::testing::Return;

/// a mock which answers like a lidar which has nothing to say, after the scripted answers
void answerWithBadFramesAfterwards(MockDepthImageProvider& lidar)
{
    ON_CALL(lidar, read3d()).WillByDefault(Return(StatusOr<DecodedFrame3D>{Status::BAD}));
    ON_CALL(lidar, read2d()).WillByDefault(Return(StatusOr<DecodedFrame2D>{Status::BAD}));
}

} // namespace

TEST(DepthImageReaderTest, AReaderWithoutSinksRuns)
{
    MockDepthImageProvider lidar;
    answerWithBadFramesAfterwards(lidar);
    EXPECT_CALL(lidar, read3d()).Times(AtLeast(1));
    Reader reader{lidar, {}};

    reader.setMode(Mode::Mode3D);
    reader.start();
    std::this_thread::sleep_for(10ms);
    reader.stop();

    EXPECT_FALSE(reader.failedToRead());
}

TEST(DepthImageReaderTest, ANullSinkIsRejected)
{
    MockDepthImageProvider lidar;
    RecordingSink<Sink3D> sink3d;
    RecordingSink<Sink2D> sink2d;

    EXPECT_THROW((Reader{lidar, {.sinks3d = {&sink3d, nullptr}}}), std::invalid_argument);
    EXPECT_THROW((Reader{lidar, {.sinks2d = {nullptr}}}), std::invalid_argument);
    EXPECT_NO_THROW((Reader{lidar, {.sinks3d = {&sink3d}, .sinks2d = {&sink2d}}}));
}

TEST(DepthImageReaderTest, EverySinkGetsEveryFrameInOrder)
{
    MockDepthImageProvider lidar;
    answerWithBadFramesAfterwards(lidar);
    RecordingSink<Sink3D> first;
    RecordingSink<Sink3D> second;
    EXPECT_CALL(lidar, read3d())
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(1, 100)}))
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(2, 200)}))
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(3, 300)}))
            .WillRepeatedly(Return(StatusOr<DecodedFrame3D>{Status::BAD}));
    Reader reader{lidar, {.sinks3d = {&first, &second}}};

    reader.setMode(Mode::Mode3D);
    reader.start();
    ASSERT_TRUE(first.waitFor(3));
    ASSERT_TRUE(second.waitFor(3));
    reader.stop();

    for (const auto* sink : {&first, &second})
    {
        const auto seen = sink->seen();
        ASSERT_EQ(seen.size(), 3u);
        EXPECT_EQ(seen[0].pixel, 1u);
        EXPECT_EQ(seen[1].pixel, 2u);
        EXPECT_EQ(seen[2].pixel, 3u);
    }
}

TEST(DepthImageReaderTest, FramesWhichWereNotReceivedAreNotGivenToTheSinks)
{
    MockDepthImageProvider lidar;
    RecordingSink<Sink3D> sink;
    EXPECT_CALL(lidar, read3d())
            .WillOnce(Return(StatusOr<DecodedFrame3D>{Status::BAD}))
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(7, 5)}))
            .WillOnce(Return(StatusOr<DecodedFrame3D>{Status::BAD}))
            .WillRepeatedly(Return(StatusOr<DecodedFrame3D>{Status::BAD}));
    Reader reader{lidar, {.sinks3d = {&sink}}};

    reader.setMode(Mode::Mode3D);
    reader.start();
    ASSERT_TRUE(sink.waitFor(1));
    std::this_thread::sleep_for(20ms);
    reader.stop();

    ASSERT_EQ(sink.seen().size(), 1u);
    EXPECT_EQ(sink.seen().front().pixel, 7u);
}

TEST(DepthImageReaderTest, WithoutATimestampSourceTheTimeOfReceptionIsKept)
{
    MockDepthImageProvider lidar;
    answerWithBadFramesAfterwards(lidar);
    RecordingSink<Sink3D> sink;
    EXPECT_CALL(lidar, read3d())
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(1, 4242)}))
            .WillRepeatedly(Return(StatusOr<DecodedFrame3D>{Status::BAD}));
    Reader reader{lidar, {.sinks3d = {&sink}}};

    reader.setMode(Mode::Mode3D);
    reader.start();
    ASSERT_TRUE(sink.waitFor(1));
    reader.stop();

    EXPECT_EQ(sink.seen().front().timestamp, 4242);
    EXPECT_EQ(sink.seen().front().frameTimestamp, 4242);
}

TEST(DepthImageReaderTest, TheTimestampSourceDecidesTheTimestampTheSinksGet)
{
    MockDepthImageProvider lidar;
    RecordingSink<Sink3D> sink;
    EXPECT_CALL(lidar, read3d())
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(1, 10)}))
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(2, 20)}))
            .WillRepeatedly(Return(StatusOr<DecodedFrame3D>{Status::BAD}));
    std::vector<std::int64_t> asked;
    Reader reader{lidar, {.sinks3d = {&sink}}, [&asked](Timestamp received)
    {
        asked.push_back(toNanoseconds(received));
        return fromNanoseconds(1000 * static_cast<std::int64_t>(asked.size()));
    }};

    reader.setMode(Mode::Mode3D);
    reader.start();
    ASSERT_TRUE(sink.waitFor(2));
    reader.stop();

    EXPECT_EQ(asked, (std::vector<std::int64_t>{10, 20})) << "asked once per frame, with the time of reception";
    const auto seen = sink.seen();
    EXPECT_EQ(seen[0].timestamp, 1000);
    EXPECT_EQ(seen[1].timestamp, 2000);
    EXPECT_EQ(seen[0].frameTimestamp, 10) << "the frame keeps its own time of reception";
}

TEST(DepthImageReaderTest, The2dModeReadsTheTwoDimensionalFramesForTheSinksOfThatKind)
{
    MockDepthImageProvider lidar;
    RecordingSink<Sink2D> sink2d;
    RecordingSink<Sink3D> sink3d;
    DecodedFrame2D frame;
    frame.image.fill(9);
    frame.frame.setTimestamp(fromNanoseconds(3));
    EXPECT_CALL(lidar, read3d()).Times(0);
    EXPECT_CALL(lidar, read2d())
            .WillOnce(Return(StatusOr<DecodedFrame2D>{frame}))
            .WillRepeatedly(Return(StatusOr<DecodedFrame2D>{Status::BAD}));
    Reader reader{lidar, {.sinks3d = {&sink3d}, .sinks2d = {&sink2d}}};

    reader.setMode(Mode::Mode2D);
    reader.start();
    ASSERT_TRUE(sink2d.waitFor(1));
    reader.stop();

    EXPECT_EQ(sink2d.seen().front().pixel, 9u);
    EXPECT_TRUE(sink3d.seen().empty());
}

TEST(DepthImageReaderTest, CallingStopManyTimesIsFine)
{
    MockDepthImageProvider lidar;
    answerWithBadFramesAfterwards(lidar);
    Reader reader{lidar, {}};

    reader.setMode(Mode::Mode3D);
    reader.start();
    std::this_thread::sleep_for(6ms);
    reader.stop();

    EXPECT_NO_THROW(reader.stop());
}

TEST(DepthImageReaderTest, AnExceptionOfTheLidarEndsTheReadingAndIsReported)
{
    MockDepthImageProvider lidar;
    RecordingSink<Sink3D> sink;
    EXPECT_CALL(lidar, read3d())
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(1, 1)}))
            .WillOnce(testing::Throw(std::runtime_error("Lidar error!")));
    Reader reader{lidar, {.sinks3d = {&sink}}};

    reader.setMode(Mode::Mode3D);
    EXPECT_NO_THROW(reader.start());
    std::this_thread::sleep_for(20ms);
    reader.stop();

    EXPECT_TRUE(reader.failedToRead());
    EXPECT_EQ(sink.seen().size(), 1u) << "the frame before the failure was delivered";
}

TEST(DepthImageReaderTest, WithoutSetModeTheReaderReads3dFrames)
{
    MockDepthImageProvider lidar;
    answerWithBadFramesAfterwards(lidar);
    RecordingSink<Sink3D> sink;
    EXPECT_CALL(lidar, read2d()).Times(0);
    EXPECT_CALL(lidar, read3d())
            .WillOnce(Return(StatusOr<DecodedFrame3D>{decoded3d(4, 1)}))
            .WillRepeatedly(Return(StatusOr<DecodedFrame3D>{Status::BAD}));
    Reader reader{lidar, {.sinks3d = {&sink}}};

    reader.start();
    ASSERT_TRUE(sink.waitFor(1));
    reader.stop();

    EXPECT_EQ(sink.seen().front().pixel, 4u);
}

TEST(DepthImageReaderTest, FailedToReadIsFalseUntilTheLidarThrows)
{
    MockDepthImageProvider lidar;
    EXPECT_CALL(lidar, read3d()).WillOnce(testing::Throw(std::runtime_error("Lidar error!")));
    Reader reader{lidar, {}};
    EXPECT_FALSE(reader.failedToRead());

    testing::internal::CaptureStderr();
    reader.start();
    std::this_thread::sleep_for(20ms);
    reader.stop();
    testing::internal::GetCapturedStderr();

    EXPECT_TRUE(reader.failedToRead());
}

TEST(DepthImageReaderTest, StoppingWithoutStartingIsFine)
{
    MockDepthImageProvider lidar;
    EXPECT_CALL(lidar, read3d()).Times(0);
    EXPECT_CALL(lidar, read2d()).Times(0);
    Reader reader{lidar, {}};

    EXPECT_NO_THROW(reader.stop());
    EXPECT_FALSE(reader.failedToRead());
}

TEST(DepthImageReaderTest, TheDestructorStopsTheReading)
{
    MockDepthImageProvider lidar;
    answerWithBadFramesAfterwards(lidar);
    EXPECT_CALL(lidar, read3d()).Times(AtLeast(1));
    RecordingSink<Sink3D> sink;
    {
        Reader reader{lidar, {.sinks3d = {&sink}}};
        reader.start();
        std::this_thread::sleep_for(10ms);
    }   // no explicit stop: the mock is verified below only if the thread has ended
    testing::Mock::VerifyAndClearExpectations(&lidar);
}

} // namespace lidar_viewer::tests::units
