#ifndef LIDAR_VIEWER_DEPTHIMAGEREADER_H
#define LIDAR_VIEWER_DEPTHIMAGEREADER_H

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"

#include <atomic>
#include <chrono>
#include <string>
#include <thread>

namespace lidar_viewer::dev::cyglidar
{

template < class DepthImageProvider >
class DepthImageReader
{
public:

    explicit DepthImageReader(DepthImageProvider &lidar)
            : lidar{lidar}
            , stopThread{false}
            , rxFuture{}
    { }

    ~DepthImageReader() noexcept
    {
        stop();
    }

    /// start measurement receival thread
    void start(DepthImageProvider::Mode mode)
    {
        using namespace std::string_literals;
        using namespace std::chrono_literals;
        rxFuture = std::async([this, mode]()
          {
              try
              {
                  for( ; !stopThread.load() ; )
                  {
                      mode == DepthImageProvider::Mode::Mode3D ? lidar.readAndParse3dFrame()
                                       : mode == DepthImageProvider::Mode::Mode2D ? lidar.readAndParse2dFrame()
                                       : (void)mode; // TODO: dual mode
                      std::this_thread::sleep_for(2ms);
                  }
              }
              catch (std::exception const & e)
              {
                  std::stringstream sstream{};
                  std::cerr << "Exception in point cloud reader operation: \n"s << e.what() << '\n';
              }
              catch (...)
              {
                  std::cerr << "Unknown exception in point cloud reader operation\n";
              }
          });
    }


    /// stop measurement receival thread
    void stop()
    {
        if ( stopThread.load() )
        {
            return ;
        }
        stopThread.store(true);
        if (rxFuture.valid())
        {
            rxFuture.wait();
        }
    }

    DepthImageReader(const DepthImageReader&) = delete;
    DepthImageReader& operator = (const DepthImageReader&) = delete;
    DepthImageReader(DepthImageReader&&) = delete;
    DepthImageReader& operator = (DepthImageReader&&) = delete;

private:

    DepthImageProvider& lidar;
    std::atomic<bool> stopThread;
    std::future<void> rxFuture;
};

} // namespace lidar_viewer::dev::cyglidar

#endif //LIDAR_VIEWER_DEPTHIMAGEREADER_H
