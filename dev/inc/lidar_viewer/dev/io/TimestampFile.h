#ifndef LIDAR_VIEWER_TIMESTAMPFILE_H
#define LIDAR_VIEWER_TIMESTAMPFILE_H

#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <optional>

namespace lidar_viewer::dev::io
{

/// Timestamps of a recording are kept in a file next to the raw frames, so old recordings still work. Little endian layout:
/// "LVTS", the version (4 bytes, 1), then one signed 64 bit count of nanoseconds of the Clock per frame (see toNanoseconds()).
namespace timestamp_file
{

inline constexpr std::array<char, 4> Magic{'L', 'V', 'T', 'S'};
inline constexpr std::uint32_t Version = 1;
inline constexpr std::size_t HeaderSize = 8;
inline constexpr std::size_t RecordSize = 8;

} // namespace timestamp_file

namespace timestamp_file
{

/// the little endian bytes of the lowest `bytes` bytes of `value`
inline void putLittleEndian(std::uint8_t* destination, std::uint64_t value, const std::size_t bytes)
{
    for (std::size_t i = 0; i < bytes; ++i)
    {
        destination[i] = static_cast<std::uint8_t>((value >> (8 * i)) & 0xffu);
    }
}

inline std::uint64_t getLittleEndian(const std::uint8_t* source, const std::size_t bytes)
{
    std::uint64_t value = 0;
    for (std::size_t i = 0; i < bytes; ++i)
    {
        value |= static_cast<std::uint64_t>(source[i]) << (8 * i);
    }
    return value;
}

} // namespace timestamp_file

/// Writes the timestamps of a recording: the header when created, then one record per write(). Every piece is a single
/// write() to the stream, which is expected to put it away at once (as BinaryFile does).
class TimestampWriter
{
public:
    /// writes the header to `out`, which must outlive the writer
    explicit TimestampWriter(IoStream& out)
        : stream{out}
    {
        std::array<std::uint8_t, timestamp_file::HeaderSize> header{};
        std::copy(timestamp_file::Magic.begin(), timestamp_file::Magic.end(), header.begin());
        timestamp_file::putLittleEndian(header.data() + timestamp_file::Magic.size(), timestamp_file::Version, 4);
        stream.write(header.data(), static_cast<unsigned int>(header.size()));
    }

    /// appends the timestamp of the next frame
    void write(const Timestamp timestamp)
    {
        std::array<std::uint8_t, timestamp_file::RecordSize> record{};
        timestamp_file::putLittleEndian(record.data(), static_cast<std::uint64_t>(toNanoseconds(timestamp)), record.size());
        stream.write(record.data(), static_cast<unsigned int>(record.size()));
        ++written;
    }

    /// number of timestamps written
    [[nodiscard]] std::size_t count() const noexcept
    {
        return written;
    }

private:
    IoStream& stream;
    std::size_t written{0};
};

/// Reads the timestamps of a recording written by TimestampWriter. A read which returns fewer bytes than asked for is the end
/// of the file: after it the stream is not read again.
class TimestampReader
{
public:
    /// reads the header from `in`, which must outlive the reader
    explicit TimestampReader(IoStream& in)
        : stream{in}
    {
        std::array<std::uint8_t, timestamp_file::HeaderSize> header{};
        headerValid = readAll(header)
                && std::equal(timestamp_file::Magic.begin(), timestamp_file::Magic.end(), header.begin())
                && timestamp_file::getLittleEndian(header.data() + timestamp_file::Magic.size(), 4) == timestamp_file::Version;
        ended = !headerValid;
    }

    /// true when the stream starts with a header of a supported version
    [[nodiscard]] bool valid() const noexcept
    {
        return headerValid;
    }

    /// The timestamp of the next frame, or nothing when there are no more records, the last is cut short or the header is invalid.
    std::optional<Timestamp> next()
    {
        if (ended)
        {
            return std::nullopt;
        }
        std::array<std::uint8_t, timestamp_file::RecordSize> record{};
        if (!readAll(record))
        {
            return std::nullopt;
        }
        ++readCount;
        return fromNanoseconds(static_cast<std::int64_t>(timestamp_file::getLittleEndian(record.data(), record.size())));
    }

    /// number of timestamps read so far
    [[nodiscard]] std::size_t count() const noexcept
    {
        return readCount;
    }

private:
    /// fills the whole buffer or marks the end of the file
    template <std::size_t N>
    bool readAll(std::array<std::uint8_t, N>& buffer)
    {
        // the file is data at hand: nothing to wait for
        if (stream.read(buffer.data(), static_cast<unsigned int>(N), std::chrono::milliseconds{0}) != N)
        {
            ended = true;
            return false;
        }
        return true;
    }

    IoStream& stream;
    bool headerValid{false};
    bool ended{false};
    std::size_t readCount{0};
};

/// Timestamps for the frames of a replayed recording (see CygLidarD1::TimestampSource): frame k gets the k-th recorded
/// timestamp; frames without a record are spaced by a fixed period from the last known timestamp.
class ReplayTimestamps
{
public:
    /// no timestamp file: every frame is spaced by the period from the first one
    /// @param fallbackPeriod spacing of the frames which have no recorded timestamp (an assumption)
    explicit ReplayTimestamps(const std::chrono::nanoseconds fallbackPeriod = std::chrono::milliseconds{100})
        : period{fallbackPeriod}
    {}

    /// @param recorded the timestamp file; must outlive this object
    /// @param fallbackPeriod spacing of the frames which have no recorded timestamp (an assumption)
    explicit ReplayTimestamps(IoStream& recorded,
                              const std::chrono::nanoseconds fallbackPeriod = std::chrono::milliseconds{100})
        : reader{std::in_place, recorded}
        , period{fallbackPeriod}
    {}

    /// the timestamp of the next frame; `received` is the time at which it was read
    Timestamp operator ()(const Timestamp received)
    {
        if (reader)
        {
            if (const auto recordedTimestamp = reader->next())
            {
                last = *recordedTimestamp;
                return *last;
            }
        }
        last = last ? *last + std::chrono::duration_cast<Clock::duration>(period) : received;
        return *last;
    }

    /// true when the timestamp file was given and has a valid header
    [[nodiscard]] bool hasRecordedTimestamps() const noexcept
    {
        return reader && reader->valid();
    }

private:
    std::optional<TimestampReader> reader;
    std::optional<Timestamp> last;
    std::chrono::nanoseconds period;
};

} // namespace lidar_viewer::dev::io

#endif //LIDAR_VIEWER_TIMESTAMPFILE_H
