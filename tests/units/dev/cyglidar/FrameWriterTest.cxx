#include "../FakeLidarStream.h"
#include "../MemoryFile.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/DepthImageReader.h"
#include "lidar_viewer/dev/cyglidar/FrameWriter.h"
#include "lidar_viewer/dev/io/TimestampFile.h"

#include <gtest/gtest.h>

#include <atomic>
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

Frame3D frameMarked(const uint8_t mark)
{
    Frame3D::Payload payload{};
    payload[1] = mark;
    return Frame3D{payload};
}

std::vector<uint8_t> rawOf(const Frame3D& frame)
{
    return {frame.raw(), frame.raw() + frame.rawSize()};
}

std::vector<std::int64_t> timestampsIn(const std::vector<uint8_t>& file)
{
    MemoryFile in{file};
    TimestampReader reader{*in.ioStream};
    std::vector<std::int64_t> result;
    while (const auto timestamp = reader.next())
    {
        result.push_back(toNanoseconds(*timestamp));
    }
    return result;
}

/// a stream which cannot be written
class BrokenStream : public IoStreamBase
{
public:
    void open() override {}
    unsigned int read(void*, unsigned int, const std::chrono::milliseconds) const override { return 0; }
    void write(const void*, unsigned int, bool) const override { throw std::runtime_error{"disk is gone"}; }
    void close() const override {}
};

/// a stream whose writes wait until the test opens the gate
class GatedStream : public IoStreamBase
{
public:
    void open() override {}
    unsigned int read(void*, unsigned int, const std::chrono::milliseconds) const override { return 0; }
    void write(const void*, unsigned int size, bool) const override
    {
        while (!gate.load())
        {
            std::this_thread::sleep_for(1ms);
        }
        written += size;
    }
    void close() const override {}

    mutable std::atomic<bool> gate{false};
    mutable std::atomic<std::size_t> written{0};
};

struct Fixture
{
    MemoryFile frames;
    MemoryFile timestamps;
    FrameQueue3D queue;
};

} // namespace

TEST(FrameWriterTest, TheHeaderOfTheTimestampFileIsWrittenAtOnce)
{
    Fixture f;

    FrameWriter writer{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};

    EXPECT_EQ(f.timestamps.bytes().size(), 8u);
    MemoryFile in{f.timestamps.bytes()};
    EXPECT_TRUE(TimestampReader{*in.ioStream}.valid());
    EXPECT_TRUE(f.frames.bytes().empty());
}

TEST(FrameWriterTest, EveryQueuedFrameIsWrittenOnceWithItsTimestamp)
{
    Fixture f;
    std::vector<uint8_t> expectedFrames;
    for (uint8_t i = 1; i <= 5; ++i)
    {
        f.queue.consume(frameMarked(i), DepthImage3D{}, fromNanoseconds(100 * i));
        const auto raw = rawOf(frameMarked(i));
        expectedFrames.insert(expectedFrames.end(), raw.begin(), raw.end());
    }
    FrameWriter writer{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};

    writer.start();
    writer.stop();   // nothing is lost by stopping at once: the queue is written first

    EXPECT_EQ(f.frames.bytes(), expectedFrames);
    EXPECT_EQ(timestampsIn(f.timestamps.bytes()), (std::vector<std::int64_t>{100, 200, 300, 400, 500}));
    EXPECT_EQ(f.frames.stream->writeCalls(), 5u) << "a frame is one write";
    EXPECT_EQ(writer.written(), 5u);
    EXPECT_FALSE(writer.failed());
    EXPECT_EQ(f.queue.peek(), nullptr);
}

TEST(FrameWriterTest, FramesQueuedWhileItRunsAreWritten)
{
    Fixture f;
    FrameWriter writer{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};
    writer.start();

    for (uint8_t i = 1; i <= 4; ++i)
    {
        f.queue.consume(frameMarked(i), DepthImage3D{}, fromNanoseconds(i));
        std::this_thread::sleep_for(7ms);
    }
    writer.stop();

    EXPECT_EQ(timestampsIn(f.timestamps.bytes()), (std::vector<std::int64_t>{1, 2, 3, 4}));
    EXPECT_EQ(f.frames.bytes().size(), 4u * frameMarked(1).rawSize());
}

TEST(FrameWriterTest, TheFramesAndTheTimestampsStayPairedWhenFramesAreDropped)
{
    Fixture f;
    constexpr uint8_t sent = 40;   // more than the queue holds, nobody takes them yet
    for (uint8_t i = 1; i <= sent; ++i)
    {
        f.queue.consume(frameMarked(i), DepthImage3D{}, fromNanoseconds(i));
    }
    FrameWriter writer{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};

    writer.start();
    writer.stop();

    const auto stamps = timestampsIn(f.timestamps.bytes());
    EXPECT_EQ(stamps.size(), FrameQueue3D::capacity());
    EXPECT_EQ(f.queue.dropped(), sent - FrameQueue3D::capacity());
    EXPECT_EQ(f.frames.bytes().size(), stamps.size() * frameMarked(1).rawSize()) << "one timestamp per frame";
    const auto frameSize = frameMarked(1).rawSize();
    const auto written = f.frames.bytes();
    for (std::size_t i = 0; i < stamps.size(); ++i)
    {
        // the mark of a frame (the second byte of its payload, after the 3 of the header and the 2 of the length) is the
        // number of its timestamp
        const auto* frame = written.data() + i * frameSize;
        EXPECT_EQ(static_cast<std::int64_t>(frame[3 + 2 + 1]), stamps[i]) << "frame " << i;
    }
}

TEST(FrameWriterTest, TheReaderThreadDoesNotWaitForTheDisk)
{
    auto gated = std::make_unique<GatedStream>();
    auto* slow = gated.get();
    IoStream frames{std::move(gated)};
    MemoryFile timestamps;
    FrameQueue3D queue;
    FrameWriter writer{queue, frames, *timestamps.ioStream};
    writer.start();

    const auto before = std::chrono::steady_clock::now();
    for (uint8_t i = 1; i <= 5; ++i)
    {
        queue.consume(frameMarked(i), DepthImage3D{}, fromNanoseconds(i));   // the writer is stuck in its first write
    }
    const auto spent = std::chrono::steady_clock::now() - before;

    EXPECT_LT(spent, 200ms);
    slow->gate.store(true);
    writer.stop();
    EXPECT_EQ(writer.written(), 5u);
    EXPECT_EQ(slow->written.load(), 5u * frameMarked(1).rawSize());
}

TEST(FrameWriterTest, AFailureToWriteIsReportedAndDoesNotEscape)
{
    FrameQueue3D queue;
    IoStream frames{std::make_unique<BrokenStream>()};
    MemoryFile timestamps;
    FrameWriter writer{queue, frames, *timestamps.ioStream};
    queue.consume(frameMarked(1), DepthImage3D{}, fromNanoseconds(1));

    EXPECT_NO_THROW({
        writer.start();
        std::this_thread::sleep_for(30ms);
        writer.stop();
    });

    EXPECT_TRUE(writer.failed());
    EXPECT_EQ(writer.written(), 0u);
}

TEST(FrameWriterTest, StoppingTwiceOrWithoutStartingIsFine)
{
    Fixture f;
    FrameWriter never{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};
    EXPECT_NO_THROW(never.stop());

    Fixture g;
    FrameWriter writer{g.queue, *g.frames.ioStream, *g.timestamps.ioStream};
    writer.start();
    writer.stop();
    EXPECT_NO_THROW(writer.stop());
}

TEST(FrameWriterTest, TheDestructorWritesTheQueuedFrames)
{
    Fixture f;
    for (uint8_t i = 1; i <= 3; ++i)
    {
        f.queue.consume(frameMarked(i), DepthImage3D{}, fromNanoseconds(i));
    }
    {
        FrameWriter writer{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};
        writer.start();
    }   // no explicit stop

    EXPECT_EQ(timestampsIn(f.timestamps.bytes()), (std::vector<std::int64_t>{1, 2, 3}));
    EXPECT_EQ(f.queue.peek(), nullptr);
}

TEST(FrameWriterTest, ARecordedTimestampFileDrivesTheReplay)
{
    Fixture f;
    for (const std::int64_t ns : {1'000'000'000, 1'040'000'000, 1'090'000'000})
    {
        f.queue.consume(Frame3D{}, DepthImage3D{}, fromNanoseconds(ns));
    }
    FrameWriter writer{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};
    writer.start();
    writer.stop();

    MemoryFile recorded{f.timestamps.bytes()};
    ReplayTimestamps replay{*recorded.ioStream};

    EXPECT_TRUE(replay.hasRecordedTimestamps());
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(0))), 1'000'000'000);
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(0))), 1'040'000'000);
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(0))), 1'090'000'000);
}

TEST(FrameWriterTest, RecordsTheFramesOfARealDeviceThroughTheReader)
{
    // five frames come from a device; the reader hands them to the queue, the writer records them
    FakeLidar fake;
    std::vector<uint8_t> sent;
    for (uint8_t i = 1; i <= 5; ++i)
    {
        fake.stream->appendFrame(frameMarked(i));
        const auto raw = rawOf(frameMarked(i));
        sent.insert(sent.end(), raw.begin(), raw.end());
    }
    fake.stream->hook = [](size_t index)
    {
        if (index % 3 == 0)
        {
            std::this_thread::sleep_for(10ms);   // before the header of every frame
        }
    };
    CygLidarD1 lidar{*fake.ioStream};
    Fixture f;
    DepthImageReader<CygLidarD1> reader{lidar, {.sinks3d = {&f.queue}}};
    FrameWriter writer{f.queue, *f.frames.ioStream, *f.timestamps.ioStream};

    writer.start();
    reader.setMode(CygLidarD1::Mode::Mode3D);
    reader.start();
    std::this_thread::sleep_for(300ms);   // plenty for five frames; then the device has no more data and the reader ends
    reader.stop();
    writer.stop();

    EXPECT_EQ(f.frames.bytes(), sent);
    const auto stamps = timestampsIn(f.timestamps.bytes());
    ASSERT_EQ(stamps.size(), 5u) << "one timestamp per frame";
    for (std::size_t i = 1; i < stamps.size(); ++i)
    {
        EXPECT_LT(stamps[i - 1], stamps[i]) << "timestamps of different frames must increase";
    }
    EXPECT_EQ(f.queue.dropped(), 0u);
}

} // namespace lidar_viewer::tests::units
