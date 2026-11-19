#ifndef LIDAR_VIEWER_CYGLIDARTYPES_H
#define LIDAR_VIEWER_CYGLIDARTYPES_H

#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace lidar_viewer::dev::cyglidar
{

/// Types of the data the CygLidar D1 sends: frames as they come over the wire and the depth images decoded from them. No
/// behaviour lives here, so any part of the library (and its users) can depend on it without pulling in the device class.

/// error values the sensor puts in a depth pixel instead of a distance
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

inline constexpr unsigned int DEPTH_IMAGE_3D_WIDTH = 160u;
inline constexpr unsigned int DEPTH_IMAGE_3D_HEIGHT = 60u;
inline constexpr unsigned int DEPTH_IMAGE_2D_WIDTH = 160u;

/// the payload of a 3D frame: one byte, then 12 bits for every pixel
inline constexpr auto FRAME_SIZE_3D = static_cast<unsigned int>( 9600.f * 1.5f ) + 1u;
inline constexpr auto FRAME_SIZE_2D = 322u + 1u;

using Frame3D = Frame < FRAME_SIZE_3D >;
using Frame2D = Frame < FRAME_SIZE_2D >;

using DepthImage3D = std::array<uint16_t, DEPTH_IMAGE_3D_WIDTH * DEPTH_IMAGE_3D_HEIGHT>;
using DepthImage2D = std::array<uint16_t, DEPTH_IMAGE_2D_WIDTH>;

/// a 3D depth image together with the timestamp of the frame it was decoded from
struct TimedDepthImage3D
{
    DepthImage3D image{};
    io::Timestamp timestamp{};
};

/// the 2D depth image with its timestamp
struct TimedDepthImage2D
{
    DepthImage2D image{};
    io::Timestamp timestamp{};
};

/// a raw 3D frame with the timestamp it was given, as it is written to a recording
struct RecordedFrame3D
{
    Frame3D frame{};
    io::Timestamp timestamp{};
};

/// A frame as received together with the depth image decoded from it; the frame carries the time of reception.
struct DecodedFrame3D
{
    Frame3D frame{};
    DepthImage3D image{};
};

/// the same for the 2D frame
struct DecodedFrame2D
{
    Frame2D frame{};
    DepthImage2D image{};
};

/// width and height of the 3D depth image
inline constexpr std::pair<unsigned int, unsigned int> depthImage3dWindow() noexcept
{
    return { DEPTH_IMAGE_3D_WIDTH, DEPTH_IMAGE_3D_HEIGHT };
}

} // namespace lidar_viewer::dev::cyglidar

#endif // LIDAR_VIEWER_CYGLIDARTYPES_H
