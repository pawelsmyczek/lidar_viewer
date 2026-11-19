#ifndef LIDAR_VIEWER_CYGLIDARD1_H
#define LIDAR_VIEWER_CYGLIDARD1_H

#include "lidar_viewer/dev/io/CircularBuffer.h"
#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/StatusOr.h"
#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/cyglidar/CygLidarTypes.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <future>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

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

    static constexpr auto DEPTH_MAGES_BUFFER_SIZE = 8u;

    /// accessor function for 3d point cloud
    using DepthImage3DAccessorFunction = std::function<void( const DepthImage3D&)>;

    /// accessor function for 3d point cloud
    template <typename ...Args>
    using DepthImage3DAccessorFunctionWithArgs = std::function<void( const DepthImage3D&, Args&... )>;

    /// accessor function for 3d point cloud
    using DepthImage2DAccessorFunction = std::function<void( const DepthImage2D& )>;

    /// accessor function for 3d frame
    using Frame3DAccessorFunction = std::function<void(const Frame3D& )>;
    /// accessor function for 2d frame
    using Frame2DAccessorFunction = std::function<void(const Frame2D& )>;

    /// accessor functions which also get the timestamp of the data they receive
    using TimedDepthImage3DAccessorFunction = std::function<void( const DepthImage3D&, io::Timestamp )>;
    using TimedDepthImage2DAccessorFunction = std::function<void( const DepthImage2D&, io::Timestamp )>;
    using TimedFrame3DAccessorFunction = std::function<void( const Frame3D&, io::Timestamp )>;
    using TimedFrame2DAccessorFunction = std::function<void( const Frame2D&, io::Timestamp )>;

    /// Decides the timestamp of a frame from the time it was received. The default keeps the time of reception; a replay
    /// uses a source returning the recorded times.
    using TimestampSource = std::function<io::Timestamp( io::Timestamp received )>;

    /// modifier function for 3d point cloud
    using DepthImage3DModifierFunction = std::function<void( DepthImage3D& )>;
    /// modifier function for 3d point cloud
    using DepthImage2DModifierFunction = std::function<void( DepthImage2D& )>;

    /// ctor
    /// @param ioStream i/o stream representing lidar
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

    /// uses the 3D point cloud without modifying it, atomic access
    /// @param accessor3d function to access the 3d structure
    void use3dFrame(Frame3DAccessorFunction&& accessor3d) const;

    /// uses the 2D point cloud without modifying it, atomic access
    /// @param accessor2d function to access the 2d structure
    void use2dFrame(Frame2DAccessorFunction&& accessor2d) const;

    /// uses the 3D point cloud without modifying it, atomic access
    /// @param accessor3d function to access the 3d structure
    virtual void use3dDepthImage(DepthImage3DAccessorFunction&& accessor3d) const;

    /// uses the 3D point cloud without modifying it, atomic access
    /// @param accessor3d function to access the 3d structure
    template <typename ... Args>
    void use3dDepthImageWithArgs(DepthImage3DAccessorFunctionWithArgs<Args&...> accessor3d, Args&... args) const
    {
        std::lock_guard lGuard{rwMutex};
        if (!accessor3d)
        {
            return;
        }
        accessor3d(depthImage3d, args...);
    }

    /// uses the 2D point cloud without modifying it, atomic access
    /// @param accessor2d function to access the 2d structure
    void use2dDepthImage(DepthImage2DAccessorFunction&& accessor2d) const;

    /// Like use3dDepthImage(), but the accessor also gets the timestamp of the frame the cloud comes from; both are read under
    /// one lock. A cloud not read yet has the default (epoch) timestamp.
    /// @param accessor3d function to access the 3d structure and its timestamp
    void use3dDepthImageWithTimestamp(TimedDepthImage3DAccessorFunction&& accessor3d) const;

    /// the same for the 2D point cloud
    void use2dDepthImageWithTimestamp(TimedDepthImage2DAccessorFunction&& accessor2d) const;

    /// Like use3dFrame(), but the accessor also gets the timestamp of the frame.
    void use3dFrameWithTimestamp(TimedFrame3DAccessorFunction&& accessor3d) const;

    /// the same for the 2D frame
    void use2dFrameWithTimestamp(TimedFrame2DAccessorFunction&& accessor2d) const;

    /// Replaces the way frames are timestamped, see TimestampSource; an empty function restores the time of reception.
    void setTimestampSource(TimestampSource source);

    /// Takes the oldest 3D depth image which was not taken yet, together with its timestamp; an empty optional if there is
    /// none. Every successfully read 3D frame is queued here as well as stored as the latest image (see use3dDepthImage()),
    /// so a consumer which keeps up sees every frame. It must be called by one consumer thread only (the queue is
    /// single-consumer). When the queue is full the new images are not queued, see droppedDepthImages3d().
    [[nodiscard]] std::optional<TimedDepthImage3D> popDepthImage3d();

    /// how many 3D depth images did not fit into the queue of popDepthImage3d() since the start
    [[nodiscard]] std::size_t droppedDepthImages3d() const noexcept;

    /// Reads one 3D frame and decodes it; it stores nothing and takes no lock. The result is built in place (see
    /// io::StatusOr), so the frame and the image are not copied on their way out.
    /// @return the frame (with its time of reception) and its image; an error status if no valid frame was received
    /// @throws std::runtime_error when the stream fails
    [[nodiscard]] io::StatusOr<DecodedFrame3D> read3d();

    /// the same for the 2D frame
    [[nodiscard]] io::StatusOr<DecodedFrame2D> read2d();

    void readAndParse3dFrame();
    void readAndParse2dFrame();

    virtual bool failedToRead() const;

    CygLidarD1(const CygLidarD1&) = delete;
    CygLidarD1& operator = (const CygLidarD1&) = delete;
    CygLidarD1(CygLidarD1&&) = delete;
    CygLidarD1& operator = (CygLidarD1&&) = delete;

    /// dtor, disables communication with lidar
    virtual ~CygLidarD1() noexcept;

private:

    template < typename Frame, typename ParsingFunction, typename TargetDepthImage>
    bool readAndParseFrame( Frame& returnedFrame, ParsingFunction&& parsingFunction, TargetDepthImage& targetDepthImage,
                            io::Timestamp& targetTimestamp)
    {
        try
        {
            const auto status = read(ioStream, returnedFrame);
            if(status == io::Status::BAD)
            {
                return false;
            }
            parsingFunction(returnedFrame, targetDepthImage);
            targetTimestamp = timestampSource ? timestampSource(returnedFrame.timestamp()) : returnedFrame.timestamp();
            return true;
        }
        catch (std::exception const & e)
        {
            using namespace std::string_literals;
            failureInRead = true;
            throw std::runtime_error{"Exception in read and parse : \n"s + e.what()};
        }
    }

    io::IoStream& ioStream;
    Frame < FRAME_SIZE_3D > frame3D{};
    Frame < FRAME_SIZE_2D > frame2D{};
    DepthImage3D depthImage3d{};
    DepthImage2D depthImage2d{};
    io::CircularBuffer<TimedDepthImage3D, DEPTH_MAGES_BUFFER_SIZE> depthImages3DRingBuffer{};
    std::atomic<std::size_t> droppedDepthImages3d_{0u};
    io::Timestamp timestamp3d{};
    io::Timestamp timestamp2d{};
    TimestampSource timestampSource{};
    std::atomic<bool> failureInRead{false};
    mutable std::mutex rwMutex;
};

} // namespace lidar_viewer::dev::cyglidar
#endif // LIDAR_VIEWER_CYGLIDARD1_H
