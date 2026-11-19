#ifndef LIDAR_VIEWER_DEPTHIMAGEDECODER_H
#define LIDAR_VIEWER_DEPTHIMAGEDECODER_H

#include "lidar_viewer/dev/cyglidar/CygLidarTypes.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <tuple>

namespace lidar_viewer::dev::cyglidar
{

/// Unpacks the payload of a 3D frame of the CygLidar D1 into a depth image. It is a pure function: no state, no locks and
/// no timestamps, so it can be used on any thread and tested alone.
///
/// The first byte of the payload is skipped; the rest holds two 12-bit values in every three bytes, as in the datasheet
/// (0x5D 0xC7 0xD0 -> 0x5DC, 0x7D0): the first value is the first byte and the high nibble of the second, the second value
/// is the low nibble of the second byte and the third byte.
/// @param frame the 3D frame received from the lidar
/// @param image the depth image to fill, row after row, as the sensor sends it
inline void decode3d(const Frame3D& frame, DepthImage3D& image) noexcept
{
    static_assert(std::tuple_size_v<DepthImage3D> % 2u == 0u, "the pixels come in pairs");
    static_assert(std::tuple_size_v<Frame3D::Payload> == 1u + std::tuple_size_v<DepthImage3D> / 2u * 3u,
                  "the payload must hold exactly the pixels of the image");

    const auto& payload = *frame.payload();
    auto imageIt = image.begin();
    auto payloadIt = payload.begin() + 1;
    for ( ; imageIt != image.end() && payloadIt != payload.end(); ++imageIt, ++payloadIt )
    {
        const auto firstEl = *payloadIt;
        const auto secondEl = *(++payloadIt);
        const auto thirdEl = *(++payloadIt);

        *imageIt = static_cast<uint16_t>((firstEl << 4u) | (secondEl >> 4u));
        ++imageIt;
        *imageIt = static_cast<uint16_t>(((secondEl & 0xfu) << 8u) | thirdEl);
    }
}

/// Unpacks the payload of a 2D frame of the CygLidar D1 into a depth image. Pure, like decode3d().
///
/// The first byte of the payload is skipped; every pixel is then two bytes: the low 8 bits first, then the byte whose low
/// nibble holds the high 4 bits (its high nibble is not part of the value and is ignored). Bytes after the last pixel are
/// ignored.
/// @param frame the 2D frame received from the lidar
/// @param image the depth image to fill
inline void decode2d(const Frame2D& frame, DepthImage2D& image) noexcept
{
    static_assert(std::tuple_size_v<Frame2D::Payload> >= 1u + std::tuple_size_v<DepthImage2D> * 2u,
                  "the payload must hold at least the pixels of the image");

    const auto& payload = *frame.payload();
    auto payloadIt = payload.begin() + 1;
    for (auto& pixel : image)
    {
        const auto low = *payloadIt;
        const auto high = *(++payloadIt);
        ++payloadIt;
        pixel = static_cast<uint16_t>(low | ((high & 0xfu) << 8u));
    }
}

} // namespace lidar_viewer::dev::cyglidar

#endif // LIDAR_VIEWER_DEPTHIMAGEDECODER_H
