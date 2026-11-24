#include "lidar_viewer/dev/io/SerialPort.h"
#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/FrameWriter.h"
#include "lidar_viewer/dev/cyglidar/sinks/Sinks.h"
#include "lidar_viewer/dev/cyglidar/DepthImageReader.h"
#include "lidar_viewer/dev/io/TimestampFile.h"
#include "lidar_viewer/geometry/types/CygLidarD1DepthFrame.h"
#include "lidar_viewer/geometry/types/ProportionalScreenRanges.h"
#include "lidar_viewer/ui/window/gl2/ViewManagerGl.h"
#include "lidar_viewer/ui/window/gl2/GetScreenParameters.h"
#include "lidar_viewer/ui/display/gl2/DisplayManagerGl.h"
#include "lidar_viewer/ui/drawing/gl2/DrawCube.h"
#include "lidar_viewer/ui/drawing/gl2/DrawPoint.h"
#include "lidar_viewer/ui/drawing/gl2/DrawString.h"
#include "lidar_viewer/ui/display/DisplayPointCloud.h"
#include "lidar_viewer/dev/io/BinaryFile.h"
#include "lidar_viewer/ui/display/DisplayOctreeFromPointCloud.h"
#include "lidar_viewer/ui/display/DisplayFlatDepthImage.h"
#include "lidar_viewer/ui/display/DisplayStatistics.h"

#include <chrono>
#include <filesystem>
#include <iostream>
#include <functional>
#include <memory>
#include <optional>

#include <unistd.h>
#include <csignal>
#include <termios.h>
#include <stack>

namespace
{

std::function<void(int)> handleSignal;

void signalHandler(int const sigNum)
{
    if(!handleSignal)
    {
        return;
    }
    handleSignal(sigNum);

}

std::string usageString()
{
    using namespace std::string_literals;
    auto usageStr = "Usage: \n\t./lidar_viewer"
            "\n\t\t-d [deviceName] "
            "\n\t\t-f [inputFileName] "
            "\n\t\t-b serialBaudRate { B57k6,B115k2,B250k,B3M } "
            "\n\t\t-l lidarBaudRateConfig { B57k6,B115k2,B250k,B3M } "
            "\n\t\t-m lidarMode { 2D,3D,Dual } "
            "\n\t\t-c frequencyChannel {0-15} "
            "\n\t\t-p pulseDuration (for 3D) { 0-10000 } [in ms] "
            "\n\t\t-s sensitivity {0-255}"
            "\n\t\t-o outputFileName file to write frames to"s;
    return usageStr;
}

}

int main(int argc, char** argv)
{
    using namespace lidar_viewer::dev::io;
    using namespace lidar_viewer::dev::cyglidar;
    using namespace lidar_viewer::ui;
    using namespace std::chrono_literals;
    using PulseMode = CygLidarD1::PulseDuration::PulseMode;
    using Mode = CygLidarD1::Mode;
    using BaudRate = CygLidarD1::BaudRate;

    ::signal(SIGTERM, signalHandler);
    ::signal(SIGINT, signalHandler); // Ctrl-C...

    int opt;
    CygLidarD1::Config lidarCfg{};
    Mode mode{Mode::Mode3D};   // the default, also for replaying a file (without -m)
    int speedForSerial {};
    std::string deviceName {};
    std::string inputFileName {};
    std::string outputFileName {};
    IoStream input{};
    IoStream output{};
    ViewManagerGl viewer{{
                          .x = 0u,
                          .y = 0u,
                          .w = 1596u, // 160 / 60 = 2.66(7)
                          .h = 600u
                  }};

    while( ( opt = ::getopt(argc, argv, "d:f:b:l:m:c:p:s:o:h")) != -1 )
    {
        switch ( opt )
        {
            case 'd':
                deviceName = std::string { optarg };
                break;
            case 'f':
                inputFileName = std::string { optarg };
                break;
            case 'b':
            {
                using namespace std::string_literals;
                const std::string bRate{optarg};

                speedForSerial =
                bRate == "B57k6"s? B57600:
                bRate == "B115k2"s? B115200 :
                bRate == "B250k"s? 250000 :
                bRate == "B3M"s? B3000000   :
                              250000;
                break;
            }
            case 'l':
            {
                using namespace std::string_literals;
                const std::string bRate{optarg};
                lidarCfg.baudRate =
                bRate == "B57k6"s? BaudRate::B57k6 :
                bRate == "B115k2"s? BaudRate::B115k2 :
                bRate == "B250k"s? BaudRate::B250k :
                bRate == "B3M"s? BaudRate::B3M   :
                              BaudRate::B250k;
                break;
            }
            case 'm':
            {
                using namespace std::string_literals;
                const std::string lMode{optarg};
                mode =
                lMode == "2D"s? Mode::Mode2D :
                lMode == "3D"s? Mode::Mode3D :
                lMode == "Dual"s? Mode::Dual :
                Mode::Mode3D;
                break;
            }
            case 'c':
            {
                char* endptr = nullptr;
                lidarCfg.frequencyCh = ::strtoul(optarg, &endptr, 10u);
                if(endptr == optarg || lidarCfg.frequencyCh > 0xfu)
                {
                    std::cerr << "Failed to parse the option for frequency channel\n"
                                                    << usageString() << "\n";
                    return EXIT_FAILURE;
                }
                break;
            }
            case 'p':
            {
                using PulseDuration = CygLidarD1::PulseDuration;
                char* endptr = nullptr;
                auto pulse = ::strtoul(optarg, &endptr, 10u);
                if(endptr == optarg || pulse > 10000u)
                {
                    std::cerr << "Failed to parse the option for frequency channel\n"
                                                    << usageString() << "\n";
                    return EXIT_FAILURE;
                }

                lidarCfg.pulseDuration = PulseDuration(PulseMode::Fixed3D, pulse);
                break;
            }
            case 's':
            {
                char* endptr = nullptr;
                lidarCfg.sensitivity = ::strtoul(optarg, &endptr, 10u);
                if(endptr == optarg)
                {
                    std::cerr << "Failed to parse the option for sensitivity\n"
                                                    << usageString() << "\n";
                    return EXIT_FAILURE;
                }
                break;
            }
            case 'o':
            {
                outputFileName = std::string { optarg };
                break;
            }
            case 'h':
                std::cout << usageString() << "\n";
                return 0;
            default:
                std::cerr << "No options provided" << "\n" << usageString() << "\n";
                return EXIT_FAILURE;
        }
    }

    if( !argv[1] )
    {
        std::cerr << "No options provided\n" << usageString() << "\n";
        return EXIT_FAILURE;
    }

    try
    {
        if(!deviceName.empty())
        {
            std::cout << "Opening device: " << deviceName << "\n";
            input.createAndOpen<SerialPort>(deviceName, speedForSerial);
        }
        else if(!inputFileName.empty())
        {
            std::cout << "Opening file: " << inputFileName << "\n";
            // a recording is only read: closing the viewer sends the stop request of the lidar to the input, which
            // would otherwise be written into the file
            input.createAndOpen<BinaryFile>(inputFileName, BinaryFile::OpenMode::ReadOnly);
        }
        else
        {
            std::cerr << "Can't have 2 separate lidar inputs\n" << usageString() << "\n";
            return EXIT_FAILURE;
        }

        std::cout << "Starting lidar\n";
        CygLidarD1 lidar{input};
        if(!deviceName.empty())
        {
            lidar.configure(lidarCfg);
            lidar.printDeviceInfo();
            lidar.run(mode);
        }

        // A replayed file says nothing about when its frames were measured: give them the recorded
        // times (the sidecar of the recording, "<file>.ts") or, without it, a fixed spacing.
        IoStream replayTimestampFile;
        std::optional<ReplayTimestamps> replayTimestamps;
        if(deviceName.empty())
        {
            const auto timestampFileName = inputFileName + ".ts";
            if(std::filesystem::exists(timestampFileName))
            {
                replayTimestampFile.createAndOpen<BinaryFile>(timestampFileName, BinaryFile::OpenMode::ReadOnly);
                replayTimestamps.emplace(replayTimestampFile);
            }
            else
            {
                replayTimestamps.emplace();
            }
            if(replayTimestamps->hasRecordedTimestamps())
            {
                std::cout << "Using recorded timestamps from: " << timestampFileName << "\n";
            }
            else
            {
                std::cout << "No usable timestamp file (" << timestampFileName
                          << "), frames are spaced by an assumed 100 ms\n";
            }
        }

        // frames go to the output file, their timestamps to "<output file>.ts"; the recording is the work of a thread of its
        // own, fed by a queue which is one more sink of the reader, and exists only when the output file is given
        IoStream timestampOutput;
        std::unique_ptr<FrameQueue3D> frameQueue;   // on the heap, it holds a few frames
        std::unique_ptr<FrameWriter> frameWriter;
        LatestImage3D latestImage3d;
        LatestImage2D latestImage2d;
        DepthImageReader<CygLidarD1>::Sinks sinks;
        sinks.sinks3d.push_back(&latestImage3d);
        sinks.sinks2d.push_back(&latestImage2d);
        if(!outputFileName.empty())
        {
            // a new recording: created when missing, emptied when it exists (the writer starts at the beginning,
            // so the end of an older, longer recording would remain otherwise)
            output.createAndOpen<BinaryFile>(outputFileName, BinaryFile::OpenMode::Truncate);
            const auto timestampFileName = outputFileName + ".ts";
            timestampOutput.createAndOpen<BinaryFile>(timestampFileName, BinaryFile::OpenMode::Truncate);
            frameQueue = std::make_unique<FrameQueue3D>();
            frameWriter = std::make_unique<FrameWriter>(*frameQueue, output, timestampOutput);
            sinks.sinks3d.push_back(frameQueue.get());
        }

        std::cout << "Starting to read point clouds\n";
        DepthImageReader<CygLidarD1>::TimestampSource timestampSource;   // empty: the time of reception
        if(replayTimestamps)
        {
            timestampSource = std::ref(*replayTimestamps);
        }
        DepthImageReader<CygLidarD1> depthImageReader{lidar, std::move(sinks), std::move(timestampSource)};
        depthImageReader.setMode(mode);
        depthImageReader.start();
        if(frameWriter)
        {
            frameWriter->start();
        }

        handleSignal = [&]
        (int const sigNum)
        {
            std::cout << "Received signal : " << sigNum << ", trying to stop all resources\n";
            viewer.stop();
            lidar.stop();
            depthImageReader.stop();
            input.close();
            if(frameWriter)
            {
                // after the reader: it writes what is still queued and ends
                frameWriter->stop();
                if(frameQueue->dropped() > 0 || frameWriter->failed())
                {
                    std::cerr << "Recording: " << frameWriter->written() << " frames written, "
                              << frameQueue->dropped() << " dropped" << (frameWriter->failed() ? ", the writing failed" : "") << "\n";
                }
            }
        };

        // depth proportional to the distance, so that the shape of a scene is kept in all the views;
        // the depth range must be the one the views use, they all take it from CygLidarD1DepthFrame
        lidar_viewer::geometry::types::ProportionalScreenRanges screenRange{
                lidar_viewer::geometry::types::CygLidarD1DepthFrame.depthRange};

        DisplayManagerGl displayManagerGl{viewer, std::chrono::milliseconds{16}};
        displayManagerGl.registerDisplayFunction(DisplayManagerBase::ViewType::Flat, displayFlatDepthImage, &latestImage3d
                        , std::cref(screenRange)
                        , drawing::drawPointByteColored<float>);
        displayManagerGl.registerDisplayFunction(DisplayManagerBase::ViewType::PointCloud, displayPointCloud3D, &latestImage3d
                        , std::cref(screenRange)
                        , drawing::drawPoint<float>);
        displayManagerGl.registerDisplayFunction(DisplayManagerBase::ViewType::Octree,
                         display::displayOctreeFromPointCloud,
                         &latestImage3d, std::cref(screenRange), drawing::drawCube<float>, drawing::drawPoint<float>);
        displayManagerGl.registerDisplayFunction(DisplayManagerBase::ViewType::Statistics, display::displayStatistics,
                         drawing::drawStdStringFloatPos, getScreenParameters);

        viewer.start(&argc, argv);
        displayManagerGl.start();

        std::cout << "Opening viewer\n";

    }
    catch (std::exception const& exc )
    {
        viewer.stop();
        std::cerr << "Exception thrown during viewer runtime: " << exc.what() << '\n';
        return EXIT_FAILURE;
    }
    catch( ... )
    {
        std::cerr << "Unknown exception thrown during viewer runtime\n";
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;
}
