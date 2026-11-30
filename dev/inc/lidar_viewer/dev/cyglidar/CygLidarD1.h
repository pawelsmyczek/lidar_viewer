#ifndef LIDAR_VIEWER_CYGLIDARD1_H
#define LIDAR_VIEWER_CYGLIDARD1_H

#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/StatusOr.h"
#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/cyglidar/CygLidarTypes.h"

#include <cstdint>

namespace lidar_viewer::dev::cyglidar
{

/// request frame with a 2-byte payload (command id + one argument byte)
using Req2 = lidar_viewer::dev::cyglidar::Frame<2u>;
/// request frame with a 3-byte payload (command id + two argument bytes)
using Req3 = lidar_viewer::dev::cyglidar::Frame<3u>;

/// Driver of the CygLidar D1 sensor. It encodes commands (configuration, start / stop of the measurements) as frames and
/// writes them to the stream, and reads and decodes the measurement frames the sensor sends back. It owns no resources:
/// the stream is borrowed and the class is neither copyable nor movable.
class CygLidarD1
{
public:

    /// measurement mode; the value is the id of the command which starts it
    enum class Mode: uint8_t
    {
        Mode2D  = 0x01u,    ///< 2D only: a single row of distances
        Mode3D  = 0x08u,    ///< 3D only: the full depth image
        Dual    = 0x07u     ///< 2D and 3D frames interleaved
    };

    /// baud rate of the sensor's serial link; the value is the code the sensor expects in the baud rate command
    enum class BaudRate: uint8_t
    {
        B57k6   = 0x39u,    ///< 57600 bps
        B115k2  = 0xaau,    ///< 115200 bps
        B250k   = 0x77u,    ///< 250000 bps
        B3M     = 0x55u     ///< 3000000 bps
    };

    /// frequency channel of the light source, 0-15; different channels let several sensors work side by side without
    /// interfering
    using FrequencyChannel = uint8_t;

    /// Light pulse duration (integration time) together with its mode, packed into the 16-bit value the sensor expects:
    /// the mode in the top two bits, the duration in the low 14 bits.
    class PulseDuration
    {
    public:
        /// how the sensor picks the pulse duration, already shifted to the top two bits of the packed value
        enum class PulseMode : uint16_t
        {
            Auto3D  = 0u << 14u,    ///< 3D, the sensor adjusts the duration itself
            Fixed3D = 1u << 14u,    ///< 3D, the given duration is used as is
            AutoDual  = 2u << 14u,  ///< Dual, the sensor adjusts the duration itself
            FixedDual = 3u << 14u   ///< Dual, the given duration is used as is
        };

        /// ctor
        /// @param pulseMode the mode, see PulseMode
        /// @param duration_ the duration; it must fit in 14 bits (the viewer accepts 0-10000), as it is not masked and
        ///                  higher bits would overwrite the mode
        PulseDuration(PulseMode pulseMode, uint16_t duration_);

        /// default ctor: Fixed3D with a duration of 1 (0x4001), what the sensor has always been configured with; the
        /// calibration is made with it
        PulseDuration();

        /// @return the packed value (mode | duration) as it is sent to the sensor
        [[nodiscard]] uint16_t get() const;

        PulseDuration(const PulseDuration&) = default;
        PulseDuration& operator = (const PulseDuration& ) = default;
    private:
        uint16_t duration;  ///< packed mode | duration
    };

    /// the settings configure() sends to the sensor
    struct Config
    {
        BaudRate baudRate;              ///< baud rate the sensor switches its serial link to
        FrequencyChannel frequencyCh;   ///< frequency channel, 0-15
        PulseDuration pulseDuration;    ///< light pulse duration and its mode
        uint8_t sensitivity;            ///< sensitivity, 0-255
    };

    /// ctor; sends nothing to the sensor
    /// @param ioStream i/o stream representing lidar; must outlive the lidar
    explicit CygLidarD1(io::IoStream& ioStream);

    /// Requests the device info and prints the firmware / hardware revision to std::cout. It waits for the response, so
    /// it must be called before run() (or after stop()), when no measurement frames are coming. Prints nothing if no
    /// valid response is received.
    void printDeviceInfo() const;

    /// Sends the settings of cfg to the sensor: baud rate, pulse duration, frequency channel and sensitivity, one command
    /// each, in that order. It does not wait for any acknowledgement.
    /// @note the baud rate command switches the sensor's serial link; the stream has to use the same rate for the
    ///       commands which follow (and for the frames)
    /// @param cfg the settings, see Config
    void configure(const Config cfg) const;

    /// sends the command which starts the measurements; the sensor then sends frames continuously until stop()
    /// @param mode the measurement mode, see Mode
    void run(Mode mode = Mode::Mode2D) const;

    /// sends the command which stops the measurements
    void stop() const;

    /// Reads one 3D frame and decodes it; it keeps nothing, so it can be called from one thread only (the one which reads the
    /// lidar, see DepthImageReader). The result is built in place (see io::StatusOr), so the frame and the image are not copied
    /// on their way out.
    /// @return the frame (with its time of reception) and its image; an error status if no valid frame was received
    /// @throws std::runtime_error when the stream fails
    [[nodiscard]] io::StatusOr<DecodedFrame3D> read3d() const;

    /// Reads one 2D frame and decodes it; the same as read3d() for the 2D frame.
    /// @return the frame (with its time of reception) and its image; an error status if no valid frame was received
    /// @throws std::runtime_error when the stream fails
    [[nodiscard]] io::StatusOr<DecodedFrame2D> read2d() const;

    CygLidarD1(const CygLidarD1&) = delete;
    CygLidarD1& operator = (const CygLidarD1&) = delete;
    CygLidarD1(CygLidarD1&&) = delete;
    CygLidarD1& operator = (CygLidarD1&&) = delete;

    /// dtor; sends stop() so the sensor does not keep streaming frames
    ~CygLidarD1() noexcept;

private:
    io::IoStream& ioStream;     ///< the stream the sensor is reached through; not owned
};

} // namespace lidar_viewer::dev::cyglidar
#endif // LIDAR_VIEWER_CYGLIDARD1_H
