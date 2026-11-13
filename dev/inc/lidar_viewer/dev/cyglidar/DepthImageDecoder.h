#ifndef LIDAR_VIEWER_DEPTHIMAGEDECODER_H
#define LIDAR_VIEWER_DEPTHIMAGEDECODER_H

#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"

#include <array>
#include <cstddef>
#include <cstdint>

namespace lidar_viewer::dev::cyglidar
{

/// Unpacks the payload of a 3D frame of the CygLidar D1 into a depth image. It is a pure function: no state, no locks and
/// no timestamps, so it can be used on any thread and tested alone.
///
/// The first byte of the payload is skipped; the rest holds two 12-bit values in every three bytes, as in the datasheet
/// (0x5D 0xC7 0xD0 -> 0x5DC, 0x7D0): the first value is the first byte and the high nibble of the second, the second value
/// is the low nibble of the second byte and the third byte.
/// @param payload payload of the frame: one byte, then three bytes for every two pixels
/// @param image   the depth image to fill, row after row, as the sensor sends it
template <std::size_t PayloadSize, std::size_t Pixels>
void decode3d(const std::array<uint8_t, PayloadSize>& payload, std::array<uint16_t, Pixels>& image) noexcept
{
    static_assert(Pixels % 2u == 0u, "the pixels come in pairs");
    static_assert(PayloadSize == 1u + Pixels / 2u * 3u, "the payload must hold exactly the pixels of the image");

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

/// The same for a whole frame.
template <uint16_t FrameSize, std::size_t Pixels>
void decode3d(const Frame<FrameSize>& frame, std::array<uint16_t, Pixels>& image) noexcept
{
    decode3d(*frame.payload(), image);
}

} // namespace lidar_viewer::dev::cyglidar

#endif // LIDAR_VIEWER_DEPTHIMAGEDECODER_H
