#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/DepthImageDecoder.h"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace lidar_viewer::tests::units
{

using dev::cyglidar::CygLidarD1;
using dev::cyglidar::decode3d;

namespace
{

using Payload = CygLidarD1::Frame3D::Payload;
using Image = CygLidarD1::DepthImage3D;

// the packing written independently, pixel by pixel, from the datasheet: pixel 2k is the byte 3k and the high nibble of 3k+1,
// pixel 2k+1 is the low nibble of 3k+1 and the byte 3k+2 (all after the first byte of the payload)
Image reference(const Payload& payload)
{
    Image image{};
    for (std::size_t pixel = 0u; pixel < image.size(); ++pixel)
    {
        const auto triple = 1u + (pixel / 2u) * 3u;
        image[pixel] = (pixel % 2u == 0u)
            ? static_cast<uint16_t>((payload[triple] << 4u) | (payload[triple + 1u] >> 4u))
            : static_cast<uint16_t>(((payload[triple + 1u] & 0xfu) << 8u) | payload[triple + 2u]);
    }
    return image;
}

} // namespace

TEST(DepthImageDecoderTest, DatasheetExample)
{
    Payload payload{};
    payload[0] = 0xffu;     // the first byte is not a pixel
    payload[1] = 0x5Du;
    payload[2] = 0xC7u;
    payload[3] = 0xD0u;

    Image image{};
    decode3d(payload, image);

    EXPECT_EQ(image[0], 0x5DCu);
    EXPECT_EQ(image[1], 0x7D0u);
    EXPECT_EQ(image[2], 0u);
}

TEST(DepthImageDecoderTest, FirstByteOfPayloadIsSkipped)
{
    Payload payload{};
    Image image{};
    payload[0] = 0xffu;
    decode3d(payload, image);
    for (const auto pixel : image)
    {
        ASSERT_EQ(pixel, 0u);
    }
}

TEST(DepthImageDecoderTest, ExtremeValues)
{
    Payload payload{};
    payload[1] = 0xffu; payload[2] = 0xffu; payload[3] = 0xffu;     // 0xfff, 0xfff
    payload[4] = 0x00u; payload[5] = 0x00u; payload[6] = 0x00u;     // 0, 0
    payload[7] = 0x00u; payload[8] = 0x0fu; payload[9] = 0x00u;     // 0, 0xf00

    Image image{};
    decode3d(payload, image);

    EXPECT_EQ(image[0], 0xfffu);
    EXPECT_EQ(image[1], 0xfffu);
    EXPECT_EQ(image[2], 0x000u);
    EXPECT_EQ(image[3], 0x000u);
    EXPECT_EQ(image[4], 0x000u);
    EXPECT_EQ(image[5], 0xf00u);
}

TEST(DepthImageDecoderTest, WholeImageEqualsTheIndependentReference)
{
    Payload payload{};
    uint32_t state = 12345u;        // a fixed pseudo random sequence
    for (auto& byte : payload)
    {
        state = state * 1664525u + 1013904223u;
        byte = static_cast<uint8_t>(state >> 24u);
    }

    Image image{};
    decode3d(payload, image);

    EXPECT_EQ(image, reference(payload));
}

TEST(DepthImageDecoderTest, EveryValueFitsIn12Bits)
{
    Payload payload;
    payload.fill(0xffu);

    Image image{};
    decode3d(payload, image);

    for (const auto pixel : image)
    {
        ASSERT_EQ(pixel, 0xfffu);
    }
}

TEST(DepthImageDecoderTest, FrameOverloadUsesThePayloadOfTheFrame)
{
    Payload payload{};
    uint32_t state = 777u;
    for (auto& byte : payload)
    {
        state = state * 1664525u + 1013904223u;
        byte = static_cast<uint8_t>(state >> 24u);
    }
    const CygLidarD1::Frame3D frame{payload};

    Image fromFrame{};
    Image fromPayload{};
    decode3d(frame, fromFrame);
    decode3d(payload, fromPayload);

    EXPECT_EQ(fromFrame, fromPayload);
    EXPECT_EQ(fromFrame, reference(payload));
}

TEST(DepthImageDecoderTest, OverwritesWholeImage)
{
    Payload payload{};
    Image image;
    image.fill(0xabcdu);

    decode3d(payload, image);

    for (const auto pixel : image)
    {
        ASSERT_EQ(pixel, 0u);
    }
}

} // namespace lidar_viewer::tests::units
