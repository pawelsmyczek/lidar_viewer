#include "../FakeLidarStream.h"
#include "../MemoryFile.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/io/Timestamp.h"
#include "lidar_viewer/dev/io/TimestampFile.h"

#include <gtest/gtest.h>

#include <random>
#include <string>
#include <vector>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::io;
using namespace lidar_viewer::dev::cyglidar;
using namespace std::chrono_literals;

namespace
{

std::string asString(const std::vector<std::uint8_t>& bytes)
{
    return {bytes.begin(), bytes.end()};
}

std::vector<std::uint8_t> asBytes(const std::string& text)
{
    return {text.begin(), text.end()};
}

std::string recordingOf(const std::vector<std::int64_t>& nanoseconds)
{
    MemoryFile out;
    TimestampWriter writer{*out.ioStream};
    for (const auto ns : nanoseconds)
    {
        writer.write(fromNanoseconds(ns));
    }
    return asString(out.bytes());
}

} // namespace

// ------------------------------------------------------------------ writer and reader

TEST(TimestampFileTest, TheHeaderIsWrittenWhenTheWriterIsCreated)
{
    MemoryFile out;

    TimestampWriter writer{*out.ioStream};

    EXPECT_EQ(asString(out.bytes()), std::string("LVTS\x01\x00\x00\x00", 8));
    EXPECT_EQ(writer.count(), 0u);
}

TEST(TimestampFileTest, ARecordIsAnEightByteLittleEndianCountOfNanoseconds)
{
    const auto bytes = recordingOf({0x0102030405060708});

    ASSERT_EQ(bytes.size(), 16u);
    EXPECT_EQ(bytes.substr(8), std::string("\x08\x07\x06\x05\x04\x03\x02\x01", 8));
}

TEST(TimestampFileTest, NegativeTimestampsAreWrittenAsTwosComplement)
{
    const auto bytes = recordingOf({-1});

    EXPECT_EQ(bytes.substr(8), std::string(8, '\xff'));
}

TEST(TimestampFileTest, WrittenTimestampsAreReadBackInOrder)
{
    std::mt19937_64 generator{42};
    std::vector<std::int64_t> values;
    for (int i = 0; i < 1000; ++i)
    {
        values.push_back(static_cast<std::int64_t>(generator() >> 2) - (std::int64_t{1} << 61));
    }
    MemoryFile in{asBytes(recordingOf(values))};

    TimestampReader reader{*in.ioStream};

    ASSERT_TRUE(reader.valid());
    for (const auto expected : values)
    {
        const auto timestamp = reader.next();
        ASSERT_TRUE(timestamp.has_value());
        EXPECT_EQ(toNanoseconds(*timestamp), expected);
    }
    EXPECT_FALSE(reader.next().has_value());
    EXPECT_EQ(reader.count(), values.size());
}

TEST(TimestampFileTest, TheWriterCountsWhatItWrites)
{
    MemoryFile out;
    TimestampWriter writer{*out.ioStream};

    writer.write(fromNanoseconds(1));
    writer.write(fromNanoseconds(2));

    EXPECT_EQ(writer.count(), 2u);
}

TEST(TimestampFileTest, TheHeaderAndEveryRecordAreSingleWritesToTheStream)
{
    MemoryFile out;
    TimestampWriter writer{*out.ioStream};
    EXPECT_EQ(out.stream->writeCalls(), 1u);

    writer.write(fromNanoseconds(5));
    writer.write(fromNanoseconds(6));

    EXPECT_EQ(out.stream->writeCalls(), 3u);
    EXPECT_EQ(out.bytes().size(), 8u + 2u * 8u);
}

TEST(TimestampFileTest, AfterTheEndOfTheFileTheStreamIsNotReadAgain)
{
    MemoryFile in{asBytes(recordingOf({10}))};
    TimestampReader reader{*in.ioStream};
    ASSERT_TRUE(reader.next().has_value());

    EXPECT_FALSE(reader.next().has_value());
    const auto readsAtTheEnd = in.stream->readCalls();
    EXPECT_FALSE(reader.next().has_value());
    EXPECT_FALSE(reader.next().has_value());

    EXPECT_EQ(in.stream->readCalls(), readsAtTheEnd);
}

TEST(TimestampFileTest, AnInvalidHeaderStopsTheReadingAtOnce)
{
    MemoryFile in{asBytes("not a timestamp file at all")};
    TimestampReader reader{*in.ioStream};
    ASSERT_FALSE(reader.valid());
    const auto reads = in.stream->readCalls();

    EXPECT_FALSE(reader.next().has_value());

    EXPECT_EQ(in.stream->readCalls(), reads);
}

TEST(TimestampFileTest, AFileWithoutRecordsIsValidAndEmpty)
{
    MemoryFile in{asBytes(recordingOf({}))};

    TimestampReader reader{*in.ioStream};

    EXPECT_TRUE(reader.valid());
    EXPECT_FALSE(reader.next().has_value());
}

TEST(TimestampFileTest, ACutShortLastRecordIsIgnored)
{
    auto bytes = recordingOf({10, 20, 30});
    bytes.resize(bytes.size() - 3);   // the third record is incomplete
    MemoryFile in{asBytes(bytes)};

    TimestampReader reader{*in.ioStream};

    EXPECT_EQ(toNanoseconds(*reader.next()), 10);
    EXPECT_EQ(toNanoseconds(*reader.next()), 20);
    EXPECT_FALSE(reader.next().has_value());
}

TEST(TimestampFileTest, AnInvalidHeaderIsRejected)
{
    for (const std::string& content : {std::string{}, std::string("LV"), std::string("XXXX\x01\x00\x00\x00", 8),
                                       std::string("LVTS\x02\x00\x00\x00", 8),   // another version
                                       std::string("LVTS\x01\x00", 6)})          // cut short
    {
        MemoryFile in{asBytes(content + std::string(16, '\x07'))};

        TimestampReader reader{*in.ioStream};

        EXPECT_FALSE(reader.valid()) << "content of " << content.size() << " bytes";
        EXPECT_FALSE(reader.next().has_value());
    }
}

// ------------------------------------------------------------------ replay

TEST(ReplayTimestampsTest, FramesGetTheRecordedTimestampsWhateverTheTimeOfReception)
{
    MemoryFile in{asBytes(recordingOf({1'000'000'000, 1'050'000'000, 1'090'000'000}))};
    ReplayTimestamps replay{*in.ioStream};

    EXPECT_TRUE(replay.hasRecordedTimestamps());
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(999))), 1'000'000'000);
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(5))), 1'050'000'000);
    EXPECT_EQ(toNanoseconds(replay(fromNanoseconds(123456789))), 1'090'000'000);
}

TEST(ReplayTimestampsTest, WithoutAFileFramesAreSpacedByThePeriodFromTheFirstReception)
{
    ReplayTimestamps replay{40ms};

    const auto first = replay(fromNanoseconds(5'000'000'000));
    const auto second = replay(fromNanoseconds(5'001'000'000));   // the times of reception are ignored from now on
    const auto third = replay(fromNanoseconds(9'000'000'000));

    EXPECT_FALSE(replay.hasRecordedTimestamps());
    EXPECT_EQ(toNanoseconds(first), 5'000'000'000);
    EXPECT_EQ(second - first, 40ms);
    EXPECT_EQ(third - second, 40ms);
}

TEST(ReplayTimestampsTest, TheDefaultPeriodIsOneHundredMilliseconds)
{
    ReplayTimestamps replay;

    const auto first = replay(fromNanoseconds(0));
    const auto second = replay(fromNanoseconds(0));

    EXPECT_EQ(second - first, 100ms);
}

TEST(ReplayTimestampsTest, WhenTheRecordedTimestampsRunOutTheFramesContinueWithThePeriod)
{
    MemoryFile in{asBytes(recordingOf({1'000'000'000, 1'033'000'000}))};
    ReplayTimestamps replay{*in.ioStream, 50ms};

    replay(fromNanoseconds(0));
    const auto lastRecorded = replay(fromNanoseconds(0));
    const auto extra = replay(fromNanoseconds(777));
    const auto extraAgain = replay(fromNanoseconds(888));

    EXPECT_EQ(toNanoseconds(lastRecorded), 1'033'000'000);
    EXPECT_EQ(extra - lastRecorded, 50ms);
    EXPECT_EQ(extraAgain - extra, 50ms);
}

TEST(ReplayTimestampsTest, AnInvalidFileIsTreatedAsMissing)
{
    MemoryFile in{asBytes("not a timestamp file at all")};
    ReplayTimestamps replay{*in.ioStream, 20ms};

    const auto first = replay(fromNanoseconds(1000));
    const auto second = replay(fromNanoseconds(2000));

    EXPECT_FALSE(replay.hasRecordedTimestamps());
    EXPECT_EQ(toNanoseconds(first), 1000);
    EXPECT_EQ(second - first, 20ms);
}

TEST(ReplayTimestampsTest, AFileWithOnlyAHeaderUsesThePeriodFromTheFirstFrame)
{
    MemoryFile in{asBytes(recordingOf({}))};
    ReplayTimestamps replay{*in.ioStream, 10ms};

    const auto first = replay(fromNanoseconds(500));
    const auto second = replay(fromNanoseconds(900));

    EXPECT_TRUE(replay.hasRecordedTimestamps());
    EXPECT_EQ(toNanoseconds(first), 500);
    EXPECT_EQ(second - first, 10ms);
}

TEST(ReplayTimestampsTest, ReplayedFramesOfTheDeviceCarryTheRecordedTimes)
{
    FakeLidar fake;
    for (int i = 0; i < 3; ++i)
    {
        fake.stream->appendFrame(dev::cyglidar::Frame3D{});
    }
    MemoryFile in{asBytes(recordingOf({10'000'000, 70'000'000, 120'000'000}))};
    ReplayTimestamps replay{*in.ioStream};
    CygLidarD1 lidar{*fake.ioStream};
    lidar.setTimestampSource(std::ref(replay));
    std::vector<std::int64_t> seen;

    for (int i = 0; i < 3; ++i)
    {
        lidar.readAndParse3dFrame();
        lidar.use3dDepthImageWithTimestamp([&](const auto&, Timestamp t) { seen.push_back(toNanoseconds(t)); });
    }

    EXPECT_EQ(seen, (std::vector<std::int64_t>{10'000'000, 70'000'000, 120'000'000}));
}

} // namespace lidar_viewer::tests::units
