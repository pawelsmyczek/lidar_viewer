#ifndef LIDAR_VIEWER_TIMESTAMP_H
#define LIDAR_VIEWER_TIMESTAMP_H

#include <chrono>
#include <cstdint>

namespace lidar_viewer::dev::io
{

/// Clock of all the timestamps of the lidar data: monotonic, so differences are real elapsed time; the epoch is arbitrary.
using Clock = std::chrono::steady_clock;

/// A point in time on the Clock.
using Timestamp = Clock::time_point;

/// the timestamp as a count of nanoseconds since the epoch of the Clock, for storing it
constexpr std::int64_t toNanoseconds(const Timestamp timestamp) noexcept
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(timestamp.time_since_epoch()).count();
}

/// the inverse of toNanoseconds()
constexpr Timestamp fromNanoseconds(const std::int64_t nanoseconds) noexcept
{
    return Timestamp{std::chrono::duration_cast<Clock::duration>(std::chrono::nanoseconds{nanoseconds})};
}

} // namespace lidar_viewer::dev::io

#endif //LIDAR_VIEWER_TIMESTAMP_H
