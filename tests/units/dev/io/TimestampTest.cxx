#include "lidar_viewer/dev/io/Timestamp.h"

#include <gtest/gtest.h>

#include <limits>
#include <thread>

namespace lidar_viewer::tests::units
{

using namespace lidar_viewer::dev::io;

TEST(TimestampTest, TheClockIsMonotonic)
{
    static_assert(Clock::is_steady);
    const auto first = Clock::now();
    const auto second = Clock::now();

    EXPECT_LE(first, second);
}

TEST(TimestampTest, NanosecondsRoundTrip)
{
    for (const std::int64_t value : {std::int64_t{0}, std::int64_t{1}, std::int64_t{123456789012345},
                                     std::int64_t{-5000}, std::numeric_limits<std::int64_t>::max() / 4})
    {
        EXPECT_EQ(toNanoseconds(fromNanoseconds(value)), value);
    }
}

TEST(TimestampTest, ATimestampOfTheClockSurvivesTheConversion)
{
    const auto now = Clock::now();

    EXPECT_EQ(fromNanoseconds(toNanoseconds(now)), now);
}

TEST(TimestampTest, DifferencesAreKeptByTheConversion)
{
    const auto a = fromNanoseconds(1'000'000'000);
    const auto b = fromNanoseconds(1'033'000'000);

    EXPECT_EQ(b - a, std::chrono::milliseconds{33});
}

TEST(TimestampTest, ZeroNanosecondsIsTheEpoch)
{
    EXPECT_EQ(fromNanoseconds(0), Timestamp{});
    EXPECT_EQ(toNanoseconds(Timestamp{}), 0);
}

TEST(TimestampTest, ConversionsWorkAtCompileTime)
{
    constexpr auto timestamp = fromNanoseconds(42);
    static_assert(toNanoseconds(timestamp) == 42);
    SUCCEED();
}

} // namespace lidar_viewer::tests::units
