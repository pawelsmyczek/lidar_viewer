#ifndef LIDAR_VIEWER_CYGLIDARD1_H
#define LIDAR_VIEWER_CYGLIDARD1_H

#include "lidar_viewer/dev/io/CircularBuffer.h"
#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <future>
#include <mutex>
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

    enum class ErrorCodes3D: uint16_t
    {
        LowAmplitude    = 4081u,
        AdcOverflow     = 4082u,
        Saturation      = 4083u
    };

    enum class ErrorCodes2D: uint16_t
    {
        LowAmplitude    = 16001u,
        AdcOverflow     = 16002u,
        Saturation      = 16003u,
        BadPixel        = 16004u
    };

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

    static constexpr auto FRAME_SIZE_3D = static_cast<unsigned int>( 9600.f * 1.5f ) + 1u;
    static constexpr auto FRAME_SIZE_2D = 322u + 1u;
    static constexpr auto DEPTH_MAGES_BUFFER_SIZE = 8u;

    using Frame3D = Frame < FRAME_SIZE_3D >;
    using Frame2D = Frame < FRAME_SIZE_2D >;

    using DepthImage3D = std::array<uint16_t , 160u * 60u>;
    using DepthImage2D = std::array<uint16_t , 160u>;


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

    const std::array<uint16_t , 160u * 60u>* get3dFrame() const;

    static constexpr std::pair<unsigned int, unsigned int> get3dFrameWindow() noexcept
    {
        return { 160u, 60u };
    }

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
    void readAndParseFrame( Frame& returnedFrame, ParsingFunction&& parsingFunction, TargetDepthImage& targetDepthImage,
                            io::Timestamp& targetTimestamp)
    {
        try
        {
            const auto status = read(ioStream, returnedFrame);
            if(status == io::Status::BAD)
            {
                return ;
            }
            const auto returnedPayload = returnedFrame.payload();
            parsingFunction(targetDepthImage, returnedPayload);
            targetTimestamp = timestampSource ? timestampSource(returnedFrame.timestamp()) : returnedFrame.timestamp();
        }
        catch (std::exception const & e)
        {
            using namespace std::string_literals;
            failureInRead = true;
            throw std::runtime_error{"Exception in read and parse : \n"s + e.what()};
        }
    }

    template < typename Frame, typename ParsingFunction, typename TargetDepthImageRingBuffer>
    void readAndParseFrameToBuffer( Frame& returnedFrame, ParsingFunction&& parsingFunction, TargetDepthImageRingBuffer& targetDepthImageBuffer,
                            io::Timestamp& targetTimestamp)
    {
        try
        {
            const auto status = read(ioStream, returnedFrame);
            if(status == io::Status::BAD)
            {
                return ;
            }
            const auto returnedPayload = returnedFrame.payload();


            if (auto* depthFramePtr = targetDepthImageBuffer.getCurrentWrite(); depthFramePtr)
            {
                parsingFunction(*depthFramePtr, returnedPayload);
                targetDepthImageBuffer.publishWrite();
                targetTimestamp = timestampSource ? timestampSource(returnedFrame.timestamp()) : returnedFrame.timestamp();
            }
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
    mutable io::CircularBuffer<DepthImage3D, DEPTH_MAGES_BUFFER_SIZE> depthImages3DRingBuffer{};
    io::Timestamp timestamp3d{};
    io::Timestamp timestamp2d{};
    TimestampSource timestampSource{};
    std::atomic<bool> failureInRead{false};
    mutable std::mutex rwMutex;
    mutable std::mutex pcMutex;
};

} // namespace lidar_viewer::dev::cyglidar
#endif // LIDAR_VIEWER_CYGLIDARD1_H
