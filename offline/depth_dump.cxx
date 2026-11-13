// Writes the raw depth frames of a recording for analysis with other tools (python, ...):
//
//   lidar_depth_dump recording.bin out.raw
//
// One record per distinct frame: the time since the first frame in seconds (float64, little endian), then
// 160 x 60 depth values in millimetres (uint16, row-major), as the sensor delivered them.

#include "RecordingStream.h"

#include "lidar_viewer/dev/CygLidarD1.h"
#include "lidar_viewer/dev/IoStream.h"
#include "lidar_viewer/dev/Timestamp.h"
#include "lidar_viewer/dev/TimestampFile.h"

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>

int main(int argc, char** argv)
{
    using namespace lidar_viewer;
    if (argc != 3)
    {
        std::cerr << "Usage: lidar_depth_dump recording.bin out.raw\n";
        return EXIT_FAILURE;
    }
    const std::string recording = argv[1];
    dev::IoStream input;
    input.createAndOpen<offline::RecordingStream>(recording);
    dev::CygLidarD1 lidar{input};
    std::ifstream timestampFile{recording + ".ts", std::ios::binary};
    dev::ReplayTimestamps replay{timestampFile.is_open() ? &timestampFile : nullptr};
    lidar.setTimestampSource(std::ref(replay));
    std::ofstream out{argv[2], std::ios::binary};

    dev::CygLidarD1::DepthImage3D previous{};
    dev::Timestamp lastStamp{}, firstStamp{};
    size_t frames = 0;
    for (;;)
    {
        try { lidar.readAndParse3dFrame(); } catch (const std::exception&) { break; }
        dev::CygLidarD1::DepthImage3D depth{};
        dev::Timestamp stamp{};
        lidar.use3dDepthImageWithTimestamp([&](const auto& cloud, dev::Timestamp t) { depth = cloud; stamp = t; });
        if (stamp == lastStamp || (frames > 0 && depth == previous)) { continue; }
        lastStamp = stamp;
        previous = depth;
        if (frames == 0) { firstStamp = stamp; }
        const double seconds = std::chrono::duration<double>(stamp - firstStamp).count();
        out.write(reinterpret_cast<const char*>(&seconds), sizeof seconds);
        for (const auto value : depth)
        {
            const auto v = static_cast<std::uint16_t>(value);
            out.write(reinterpret_cast<const char*>(&v), sizeof v);
        }
        ++frames;
    }
    std::cout << frames << " frames" << "\n";
}
