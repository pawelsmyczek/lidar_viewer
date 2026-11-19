// Writes a synthetic recording in the format of `lidar_viewer -o`: raw depth frames of a wavy surface
// two metres away, seen by a sensor which moves by the same step from frame to frame, and the file
// with their timestamps. The true motion is known, so it can be compared with what the odometry finds:
//
//   lidar_synthetic_recording out.bin frames step_x_mm step_y_mm step_z_mm yaw_deg [repeat] [period_ms]
//
// It uses the geometry assumed by lidar_icp_offline (depth in millimetres, field of view 60 x 32.5
// degrees, a depth noise of 2 mm).

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/io/BinaryFile.h"
#include "lidar_viewer/dev/io/TimestampFile.h"

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>

namespace
{

using namespace lidar_viewer::dev::io;
using namespace lidar_viewer::dev::cyglidar;

double surfaceZ(const double x, const double y)
{
    return 2.0 + 0.15 * std::sin(3 * x) * std::cos(4 * y) + 0.08 * std::sin(9 * x + 2 * y);
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 7)
    {
        std::cerr << "Usage: lidar_synthetic_recording out.bin frames step_x_mm step_y_mm step_z_mm yaw_deg [repeat] [period_ms]\n"
                     "  repeat      write every frame this many times, like recordings which repeat the latest frame (default 1)\n"
                     "  period_ms   time between frames (default 33)\n";
        return EXIT_FAILURE;
    }
    const std::string out = argv[1];
    const int frames = std::atoi(argv[2]);
    const double stepX = std::atof(argv[3]) / 1000.0;
    const double stepY = std::atof(argv[4]) / 1000.0;
    const double stepZ = std::atof(argv[5]) / 1000.0;
    const double yaw = std::atof(argv[6]) * M_PI / 180.0;
    const int repeat = argc > 7 ? std::atoi(argv[7]) : 1;
    const long long periodNs = (argc > 8 ? std::atoll(argv[8]) : 33) * 1'000'000LL;

    std::ofstream bin{out, std::ios::binary};
    if (!bin.is_open())
    {
        std::cerr << "Unable to open " << out << " for writing\n";
        return EXIT_FAILURE;
    }
    IoStream timestamps;
    try
    {
        timestamps.createAndOpen<BinaryFile>(out + ".ts", BinaryFile::OpenMode::Truncate);
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << "\n";
        return EXIT_FAILURE;
    }
    TimestampWriter timestampWriter{timestamps};
    std::mt19937 generator{5};
    std::normal_distribution<double> noise{0.0, 0.002};
    const double fovX = 60.0 * M_PI / 180.0;
    const double fovY = 32.5 * M_PI / 180.0;

    for (int k = 0; k < frames; ++k)
    {
        // the position of the sensor and its yaw about the vertical axis
        const double ox = k * stepX, oy = k * stepY, oz = k * stepZ, a = k * yaw;
        Frame3D::Payload payload{};
        std::array<uint16_t, 160 * 60> depth{};
        for (int y = 0; y < 60; ++y)
        {
            for (int x = 0; x < 160; ++x)
            {
                const double azimuth = (-0.5 + x / 160.0) * fovX;
                const double elevation = (0.5 - y / 60.0) * fovY;
                const double ux = std::cos(elevation) * std::sin(azimuth);
                const double uy = std::sin(elevation);
                const double uz = std::cos(elevation) * std::cos(azimuth);
                // the direction of the ray in the world, then the distance to the surface along it
                const double dx = std::cos(a) * ux + std::sin(a) * uz;
                const double dy = uy;
                const double dz = -std::sin(a) * ux + std::cos(a) * uz;
                double t = 2.0 / dz;
                for (int iteration = 0; iteration < 30; ++iteration)
                {
                    t = (surfaceZ(ox + t * dx, oy + t * dy) - oz) / dz;
                }
                depth[static_cast<size_t>(y * 160 + x)] = static_cast<uint16_t>(std::lround((t + noise(generator)) * 1000.0));
            }
        }
        // two 12 bit depths in three bytes, after one byte which the parser skips
        for (size_t i = 0; i < depth.size(); i += 2)
        {
            const uint16_t v0 = depth[i];
            const uint16_t v1 = depth[i + 1];
            const size_t o = 1 + (i / 2) * 3;
            payload[o] = static_cast<uint8_t>(v0 & 0xff);
            payload[o + 1] = static_cast<uint8_t>(((v0 >> 8) & 0xf) | ((v1 & 0xf) << 4));
            payload[o + 2] = static_cast<uint8_t>(v1 >> 4);
        }
        const Frame3D frame{payload};
        for (int r = 0; r < repeat; ++r)
        {
            bin.write(reinterpret_cast<const char*>(frame.raw()), static_cast<std::streamsize>(frame.rawSize()));
            timestampWriter.write(fromNanoseconds(1'000'000'000LL + static_cast<long long>(k) * periodNs + r));
        }
    }
    return EXIT_SUCCESS;
}
