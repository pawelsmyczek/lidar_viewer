#ifndef LIDAR_VIEWER_TESTS_MEMORYFILE_H
#define LIDAR_VIEWER_TESTS_MEMORYFILE_H

#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/IoStreamBase.h"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

namespace lidar_viewer::tests::units
{

/// A file in memory: write() appends, read() serves the bytes from the start and returns fewer than asked for (down to 0)
/// when they run out, as a file does. It counts the calls, and it can be used from two threads.
class MemoryStream
        : public dev::io::IoStreamBase
{
public:
    MemoryStream() = default;
    explicit MemoryStream(std::vector<std::uint8_t> content)
        : content{std::move(content)}
    {}

    void open() override {}

    unsigned int read(void* ptr, unsigned int size, const std::chrono::milliseconds) const override
    {
        std::lock_guard lock{mutex};
        ++reads;
        const auto available = static_cast<unsigned int>(content.size() - position);
        const auto count = std::min(size, available);
        std::copy_n(content.begin() + static_cast<long>(position), count, static_cast<std::uint8_t*>(ptr));
        position += count;
        return count;
    }

    void write(const void* ptr, unsigned int size, bool) const override
    {
        std::lock_guard lock{mutex};
        ++writes;
        const auto* bytes = static_cast<const std::uint8_t*>(ptr);
        content.insert(content.end(), bytes, bytes + size);
    }

    void close() const override {}

    [[nodiscard]] std::vector<std::uint8_t> bytes() const
    {
        std::lock_guard lock{mutex};
        return content;
    }
    [[nodiscard]] std::size_t readCalls() const
    {
        std::lock_guard lock{mutex};
        return reads;
    }
    [[nodiscard]] std::size_t writeCalls() const
    {
        std::lock_guard lock{mutex};
        return writes;
    }

private:
    mutable std::mutex mutex;
    mutable std::vector<std::uint8_t> content;
    mutable std::size_t position{0};
    mutable std::size_t reads{0};
    mutable std::size_t writes{0};
};

/// an i/o stream around a MemoryStream which the test can still reach
struct MemoryFile
{
    explicit MemoryFile(std::vector<std::uint8_t> content = {})
    {
        auto memory = std::make_unique<MemoryStream>(std::move(content));
        stream = memory.get();
        ioStream = std::make_unique<dev::io::IoStream>(std::move(memory));
    }

    [[nodiscard]] std::vector<std::uint8_t> bytes() const { return stream->bytes(); }

    MemoryStream* stream{nullptr};                ///< owned by ioStream
    std::unique_ptr<dev::io::IoStream> ioStream;
};

} // namespace lidar_viewer::tests::units

#endif //LIDAR_VIEWER_TESTS_MEMORYFILE_H
