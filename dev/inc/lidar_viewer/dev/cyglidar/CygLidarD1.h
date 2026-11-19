#ifndef LIDAR_VIEWER_CYGLIDARD1_H
#define LIDAR_VIEWER_CYGLIDARD1_H

#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/StatusOr.h"
#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/cyglidar/CygLidarTypes.h"

#include <cstdint>

namespace lidar_viewer::dev::cyglidar
{

using Req2 = lidar_viewer::dev::cyglidar::Frame<2u>;
using Req3 = lidar_viewer::dev::cyglidar::Frame<3u>;

class CygLidarD1
{
public:

    enum class Mode: uint8_t
    {
        Mode2D  = 0x01u,
        Mode3D  = 0x08u,
        Dual    = 0x07u
    };

    enum class BaudRate: uint8_t
    {
        B57k6   = 0x39u,
        B115k2  = 0xaau,
        B250k   = 0x77u,
        B3M     = 0x55u
    };

    using FrequencyChannel = uint8_t;

    class PulseDuration
    {
    public:
        enum class PulseMode : uint16_t
        {
            Auto3D  = 0u << 14u,
            Fixed3D = 1u << 14u,
            AutoDual  = 2u << 14u,
            FixedDual = 3u << 14u
        };

        PulseDuration(PulseMode pulseMode, uint16_t duration_);
        PulseDuration();

        [[nodiscard]] uint16_t get() const;

        PulseDuration(const PulseDuration&) = default;
        PulseDuration& operator = (const PulseDuration& ) = default;
    private:
        uint16_t duration;
    };

    struct Config
    {
        BaudRate baudRate;
        FrequencyChannel frequencyCh;
        PulseDuration pulseDuration;
        uint8_t sensitivity;
    };

    /// ctor
    /// @param ioStream i/o stream representing lidar; must outlive the lidar
    explicit CygLidarD1(io::IoStream& ioStream);

    ///  prints device info, firmware / hardware revision
    void printDeviceInfo() const;

    /// configures device according to definition of struct Config
    void configure(const Config cfg) const;

    /// sends a measurements receival start command according to mode
    /// @param mode take a look into Mode definition
    void run(Mode mode = Mode::Mode2D) const;

    /// stop measurement receival command
    void stop()const;

    /// Reads one 3D frame and decodes it; it keeps nothing, so it can be called from one thread only (the one which reads the
    /// lidar, see DepthImageReader). The result is built in place (see io::StatusOr), so the frame and the image are not copied
    /// on their way out.
    /// @return the frame (with its time of reception) and its image; an error status if no valid frame was received
    /// @throws std::runtime_error when the stream fails
    [[nodiscard]] io::StatusOr<DecodedFrame3D> read3d();

    /// the same for the 2D frame
    [[nodiscard]] io::StatusOr<DecodedFrame2D> read2d();

    CygLidarD1(const CygLidarD1&) = delete;
    CygLidarD1& operator = (const CygLidarD1&) = delete;
    CygLidarD1(CygLidarD1&&) = delete;
    CygLidarD1& operator = (CygLidarD1&&) = delete;

    /// dtor, disables communication with lidar
    ~CygLidarD1() noexcept;

private:
    io::IoStream& ioStream;
};

} // namespace lidar_viewer::dev::cyglidar
#endif // LIDAR_VIEWER_CYGLIDARD1_H
