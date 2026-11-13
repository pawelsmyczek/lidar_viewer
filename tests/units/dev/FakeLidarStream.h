#ifndef LIDAR_VIEWER_TESTS_FAKELIDARSTREAM_H
#define LIDAR_VIEWER_TESTS_FAKELIDARSTREAM_H

#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/IoStreamBase.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <vector>

namespace lidar_viewer::tests::units
{

/// An i/o stream which serves the bytes it was given, as the lidar would send them. Bytes can be
/// added at any time, and a function can be called before every read to simulate the delays.
class FakeLidarStream
        : public dev::io::IoStreamBase
{
public:
    /// called before the read number `index` (counted from zero)
    using ReadHook = std::function<void(size_t index)>;

    void open() override {}

    unsigned int read(void* ptr, unsigned int size, const std::chrono::milliseconds) const override
    {
        if (hook)
        {
            hook(readCount);
        }
        ++readCount;
        if (position + size > bytes.size())
        {
            throw std::runtime_error{"FakeLidarStream: out of data"};
        }
        std::copy(bytes.begin() + static_cast<long>(position), bytes.begin() + static_cast<long>(position + size),
                  static_cast<uint8_t*>(ptr));
        position += size;
        return size;
    }

    void write(const void*, unsigned int, bool) const override {}
    void close() const override {}

    /// appends the raw bytes of a frame (header, length, payload, checksum)
    template <typename FrameT>
    void appendFrame(const FrameT& frame)
    {
        bytes.insert(bytes.end(), frame.raw(), frame.raw() + frame.rawSize());
    }

    void appendBytes(const std::vector<uint8_t>& more)
    {
        bytes.insert(bytes.end(), more.begin(), more.end());
    }

    ReadHook hook;

private:
    std::vector<uint8_t> bytes;
    mutable size_t position{0};
    mutable size_t readCount{0};
};

/// an i/o stream around a FakeLidarStream which the test can still reach
struct FakeLidar
{
    FakeLidar()
    {
        auto fake = std::make_unique<FakeLidarStream>();
        stream = fake.get();
        ioStream = std::make_unique<dev::io::IoStream>(std::move(fake));
    }

    FakeLidarStream* stream{nullptr};            ///< owned by ioStream
    std::unique_ptr<dev::io::IoStream> ioStream;
};

} // namespace lidar_viewer::tests::units

#endif //LIDAR_VIEWER_TESTS_FAKELIDARSTREAM_H
