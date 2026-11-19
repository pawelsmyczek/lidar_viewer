#include "../FakeLidarStream.h"
#include "../MemoryFile.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/FrameWriter.h"
#include "lidar_viewer/dev/cyglidar/DepthImageReader.h"
#include "lidar_viewer/dev/io/Timestamp.h"
#include "lidar_viewer/dev/io/TimestampFile.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <type_traits>
#include <vector>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::io;
using namespace lidar_viewer::dev::cyglidar;
using namespace std::chrono_literals;

namespace
{

struct SimpleFrame
{
    std::vector<uint8_t> rawData;

    const uint8_t* raw() const { return rawData.data(); }
    size_t rawSize() const { return rawData.size(); }
};

/// A frame provider which hands out a fixed sequence of timestamps, one per call, repeating the last
/// one when the sequence is over. The content of a frame says which timestamp it belongs to.
class ScriptedProvider
{
public:
    explicit ScriptedProvider(std::vector<std::int64_t> nanoseconds)
        : script{std::move(nanoseconds)}
        , allServed{promise.get_future()}
    {}

    void use3dFrameWithTimestamp(const std::function<void(const SimpleFrame&, Timestamp)> accessor) const
    {
        const size_t call = calls++;
        const auto value = script[std::min(call, script.size() - 1)];
        accessor(SimpleFrame{{static_cast<uint8_t>(value / 100), 0xAA}}, fromNanoseconds(value));
        if (call + 1 == script.size() + 3 && !signalled.exchange(true))   // three more polls after the script
        {
            promise.set_value();
        }
    }

    void use3dFrame(const std::function<void(const SimpleFrame&)> accessor) const
    {
        ++plainCalls;
        accessor(SimpleFrame{{0x01, 0x02}});
    }

    /// waits until the whole script was served, with a limit
    bool waitForTheScript() const { return allServed.wait_for(3s) == std::future_status::ready; }

    mutable std::atomic<size_t> calls{0};
    mutable std::atomic<size_t> plainCalls{0};

private:
    std::vector<std::int64_t> script;
    mutable std::promise<void> promise;
    mutable std::atomic<bool> signalled{false};
    std::future<void> allServed;
};

/// a provider without timestamps
struct PlainProvider
{
    void use3dFrame(const std::function<void(const SimpleFrame&)>) const {}
};

/// remembers what is written to it
class RecordingStream
        : public IoStreamBase
{
public:
    void open() override {}
    unsigned int read(void*, unsigned int, const std::chrono::milliseconds) const override { return 0; }
    void write(const void* ptr, unsigned int size, bool) const override
    {
        std::lock_guard lock{mutex};
        const auto* bytes = static_cast<const uint8_t*>(ptr);
        writes.emplace_back(bytes, bytes + size);
    }
    void close() const override {}

    std::vector<std::vector<uint8_t>> written() const
    {
        std::lock_guard lock{mutex};
        return writes;
    }

private:
    mutable std::mutex mutex;
    mutable std::vector<std::vector<uint8_t>> writes;
};

struct Recording
{
    Recording()
    {
        auto recording = std::make_unique<RecordingStream>();
        stream = recording.get();
        ioStream = std::make_unique<IoStream>(std::move(recording));
    }

    std::vector<std::int64_t> timestamps(const std::vector<std::uint8_t>& file) const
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

    RecordingStream* stream{nullptr};   ///< owned by ioStream
    std::unique_ptr<IoStream> ioStream;
};

} // namespace

TEST(FrameWriterTimestampTest, EveryFrameIsWrittenOnceWithItsTimestamp)
{
    Recording recording;
    MemoryFile sidecar;
    ScriptedProvider provider{{100, 100, 100, 200, 200, 300, 300, 300}};
    FrameWriter<ScriptedProvider> writer{provider, *recording.ioStream, *sidecar.ioStream};

    writer.start();
    ASSERT_TRUE(provider.waitForTheScript());
    writer.stop();

    const auto frames = recording.stream->written();
    ASSERT_EQ(frames.size(), 3u) << "the repeated frames must be written once";
    EXPECT_EQ(frames[0], (std::vector<uint8_t>{1, 0xAA}));
    EXPECT_EQ(frames[1], (std::vector<uint8_t>{2, 0xAA}));
    EXPECT_EQ(frames[2], (std::vector<uint8_t>{3, 0xAA}));
    EXPECT_EQ(recording.timestamps(sidecar.bytes()), (std::vector<std::int64_t>{100, 200, 300}));
}

TEST(FrameWriterTimestampTest, ARecordedTimestampFileDrivesTheReplay)
{
    Recording recording;
    MemoryFile sidecar;
    ScriptedProvider provider{{1'000'000'000, 1'040'000'000, 1'090'000'000}};
    {
        FrameWriter<ScriptedProvider> writer{provider, *recording.ioStream, *sidecar.ioStream};
        writer.start();
        ASSERT_TRUE(provider.waitForTheScript());
        writer.stop();
    }

    MemoryFile recorded{sidecar.bytes()};
    ReplayTimestamps replay{*recorded.ioStream};

    EXPECT_TRUE(replay.hasRecordedTimestamps());
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(0))), 1'000'000'000);
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(0))), 1'040'000'000);
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(0))), 1'090'000'000);
}

TEST(FrameWriterTimestampTest, TheTimestampFileHasAsManyRecordsAsTheFrameFileHasFrames)
{
    Recording recording;
    MemoryFile sidecar;
    ScriptedProvider provider{{100, 200, 200, 300, 400, 400}};
    FrameWriter<ScriptedProvider> writer{provider, *recording.ioStream, *sidecar.ioStream};

    writer.start();
    ASSERT_TRUE(provider.waitForTheScript());
    writer.stop();

    EXPECT_EQ(recording.stream->written().size(), recording.timestamps(sidecar.bytes()).size());
    EXPECT_EQ(recording.stream->written().size(), 4u);
}

TEST(FrameWriterTimestampTest, FramesWhichWereNeverReceivedAreNotWritten)
{
    Recording recording;
    MemoryFile sidecar;
    ScriptedProvider provider{{0, 0, 0}};   // the epoch timestamp: no frame has arrived yet
    FrameWriter<ScriptedProvider> writer{provider, *recording.ioStream, *sidecar.ioStream};

    writer.start();
    ASSERT_TRUE(provider.waitForTheScript());
    writer.stop();

    EXPECT_TRUE(recording.stream->written().empty());
    EXPECT_TRUE(recording.timestamps(sidecar.bytes()).empty());
}

TEST(FrameWriterTimestampTest, TheHeaderOfTheTimestampFileIsWrittenAtOnce)
{
    Recording recording;
    MemoryFile sidecar;
    ScriptedProvider provider{{100}};

    FrameWriter<ScriptedProvider> writer{provider, *recording.ioStream, *sidecar.ioStream};

    EXPECT_EQ(sidecar.bytes().size(), 8u);
    MemoryFile in{sidecar.bytes()};
    EXPECT_TRUE(TimestampReader{*in.ioStream}.valid());
}

TEST(FrameWriterTimestampTest, WithoutATimestampFileTheOldBehaviourIsKept)
{
    Recording recording;
    ScriptedProvider provider{{100, 200}};
    FrameWriter<ScriptedProvider> writer{provider, *recording.ioStream};

    writer.start();
    std::this_thread::sleep_for(60ms);
    writer.stop();

    EXPECT_EQ(provider.calls.load(), 0u) << "the timestamped accessor must not be used";
    EXPECT_GT(provider.plainCalls.load(), 1u);
    EXPECT_GT(recording.stream->written().size(), 1u) << "the latest frame is written at every poll, as before";
}

TEST(FrameWriterTimestampTest, ATimestampFileNeedsAProviderWhichKnowsTheTimes)
{
    static_assert(std::is_constructible_v<FrameWriter<ScriptedProvider>, const ScriptedProvider&, IoStream&, IoStream&>);
    static_assert(!std::is_constructible_v<FrameWriter<PlainProvider>, const PlainProvider&, IoStream&, IoStream&>);
    static_assert(std::is_constructible_v<FrameWriter<PlainProvider>, const PlainProvider&, IoStream&>);
    static_assert(detail::TimestampedFrameProvider<CygLidarD1>);
    static_assert(!detail::TimestampedFrameProvider<PlainProvider>);
    SUCCEED();
}

TEST(FrameWriterTimestampTest, AFailureOfTheProviderDoesNotEscapeFromTheWriter)
{
    struct ThrowingProvider
    {
        void use3dFrameWithTimestamp(const std::function<void(const SimpleFrame&, Timestamp)>) const
        {
            throw std::runtime_error{"mock error"};
        }
        void use3dFrame(const std::function<void(const SimpleFrame&)>) const {}
    };
    Recording recording;
    MemoryFile sidecar;
    ThrowingProvider provider;
    FrameWriter<ThrowingProvider> writer{provider, *recording.ioStream, *sidecar.ioStream};

    EXPECT_NO_THROW({
        writer.start();
        std::this_thread::sleep_for(20ms);
        writer.stop();
    });
}

TEST(FrameWriterTimestampTest, RecordsTheFramesOfARealDeviceWithIncreasingTimestamps)
{
    // five frames arrive 25 ms apart, the writer polls every 5 ms
    FakeLidar fake;
    std::vector<std::vector<uint8_t>> sent;
    for (uint8_t i = 0; i < 5; ++i)
    {
        dev::cyglidar::Frame3D frame{};
        // the payload type is a std::array, the first payload byte tells the frames apart
        auto payload = *frame.payload();
        payload[1] = static_cast<uint8_t>(i + 1);
        const dev::cyglidar::Frame3D marked{payload};
        fake.stream->appendFrame(marked);
        sent.emplace_back(marked.raw(), marked.raw() + marked.rawSize());
    }
    fake.stream->hook = [](size_t index)
    {
        if (index % 3 == 0)
        {
            std::this_thread::sleep_for(25ms);   // before the header of every frame
        }
    };
    CygLidarD1 lidar{*fake.ioStream};
    Recording recording;
    MemoryFile sidecar;
    FrameWriter<CygLidarD1> writer{lidar, *recording.ioStream, *sidecar.ioStream};
    DepthImageReader<CygLidarD1> reader{lidar};

    writer.start();
    reader.start(CygLidarD1::Mode::Mode3D);
    std::this_thread::sleep_for(400ms);   // plenty for five frames
    reader.stop();
    writer.stop();

    const auto frames = recording.stream->written();
    const auto stamps = recording.timestamps(sidecar.bytes());
    ASSERT_GE(frames.size(), 1u);
    EXPECT_LE(frames.size(), 5u);
    EXPECT_EQ(stamps.size(), frames.size()) << "one timestamp per frame";
    for (size_t i = 1; i < stamps.size(); ++i)
    {
        EXPECT_LT(stamps[i - 1], stamps[i]) << "timestamps of different frames must increase";
    }
    for (const auto& frame : frames)
    {
        EXPECT_NE(std::find(sent.begin(), sent.end(), frame), sent.end()) << "a written frame must be one that was sent";
    }
}

} // namespace lidar_viewer::tests::units
