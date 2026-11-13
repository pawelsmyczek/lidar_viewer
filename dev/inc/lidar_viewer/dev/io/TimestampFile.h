#ifndef LIDAR_VIEWER_TIMESTAMPFILE_H
#define LIDAR_VIEWER_TIMESTAMPFILE_H

#include "lidar_viewer/dev/io/Timestamp.h"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <istream>
#include <optional>
#include <ostream>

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

/// Writes the timestamps of a recording: the header when created, then one record per write(), flushed at once.
class TimestampWriter
{
public:
    /// writes the header to `out`, which must outlive the writer
    explicit TimestampWriter(std::ostream& out)
        : stream{&out}
    {
        out.write(timestamp_file::Magic.data(), static_cast<std::streamsize>(timestamp_file::Magic.size()));
        writeLittleEndian(timestamp_file::Version, 4);
        out.flush();
    }

    /// appends the timestamp of the next frame
    void write(const Timestamp timestamp)
    {
        writeLittleEndian(static_cast<std::uint64_t>(toNanoseconds(timestamp)), timestamp_file::RecordSize);
        stream->flush();
        ++written;
    }

    /// number of timestamps written
    [[nodiscard]] std::size_t count() const noexcept
    {
        return written;
    }

private:
    void writeLittleEndian(std::uint64_t value, const std::size_t bytes)
    {
        for (std::size_t i = 0; i < bytes; ++i)
        {
            stream->put(static_cast<char>((value >> (8 * i)) & 0xffu));
        }
    }

    std::ostream* stream;
    std::size_t written{0};
};

/// Reads the timestamps of a recording written by TimestampWriter.
class TimestampReader
{
public:
    /// reads the header from `in`, which must outlive the reader
    explicit TimestampReader(std::istream& in)
        : stream{&in}
    {
        std::array<char, 4> magic{};
        in.read(magic.data(), static_cast<std::streamsize>(magic.size()));
        const auto version = readLittleEndian(4);
        headerValid = in.good() && magic == timestamp_file::Magic && version == timestamp_file::Version;
    }

    /// true when the stream starts with a header of a supported version
    [[nodiscard]] bool valid() const noexcept
    {
        return headerValid;
    }

    /// The timestamp of the next frame, or nothing when there are no more records, the last is cut short or the header is invalid.
    std::optional<Timestamp> next()
    {
        if (!headerValid)
        {
            return std::nullopt;
        }
        std::array<char, timestamp_file::RecordSize> bytes{};
        stream->read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
        if (stream->gcount() != static_cast<std::streamsize>(bytes.size()))
        {
            return std::nullopt;
        }
        std::uint64_t value = 0;
        for (std::size_t i = 0; i < bytes.size(); ++i)
        {
            value |= static_cast<std::uint64_t>(static_cast<unsigned char>(bytes[i])) << (8 * i);
        }
        ++readCount;
        return fromNanoseconds(static_cast<std::int64_t>(value));
    }

    /// number of timestamps read so far
    [[nodiscard]] std::size_t count() const noexcept
    {
        return readCount;
    }

private:
    std::uint64_t readLittleEndian(const std::size_t bytes)
    {
        std::uint64_t value = 0;
        for (std::size_t i = 0; i < bytes; ++i)
        {
            const int c = stream->get();
            if (c == std::istream::traits_type::eof())
            {
                return 0;
            }
            value |= static_cast<std::uint64_t>(static_cast<unsigned char>(c)) << (8 * i);
        }
        return value;
    }

    std::istream* stream;
    bool headerValid{false};
    std::size_t readCount{0};
};

/// Timestamps for the frames of a replayed recording (see CygLidarD1::TimestampSource): frame k gets the k-th recorded
/// timestamp; frames without a record are spaced by a fixed period from the last known timestamp.
class ReplayTimestamps
{
public:
    /// @param recorded the timestamp file, or nullptr when there is none; must outlive this object
    /// @param fallbackPeriod spacing of the frames which have no recorded timestamp (an assumption)
    explicit ReplayTimestamps(std::istream* recorded = nullptr,
                              const std::chrono::nanoseconds fallbackPeriod = std::chrono::milliseconds{100})
        : period{fallbackPeriod}
    {
        if (recorded != nullptr)
        {
            reader.emplace(*recorded);
        }
    }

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
