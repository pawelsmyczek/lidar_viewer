#ifndef LIDAR_VIEWER_DEPTHIMAGEREADER_H
#define LIDAR_VIEWER_DEPTHIMAGEREADER_H

#include "lidar_viewer/dev/cyglidar/DepthImageSink.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <functional>
#include <future>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace lidar_viewer::dev::cyglidar
{

/// The thread which reads the frames from the lidar and hands every one of them to the sinks.
/// @tparam DepthImageProvider the lidar: it has a Mode and read3d() / read2d(), each returning a StatusOr of the decoded frame
///         (see CygLidarD1)
template < class DepthImageProvider >
class DepthImageReader
{
public:
    using Mode = typename DepthImageProvider::Mode;

    /// Decides the timestamp of a frame from the time it was received. Without one the time of reception is kept; a replay
    /// of a recording gives the recorded times (see io::ReplayTimestamps).
    using TimestampSource = std::function<io::Timestamp( io::Timestamp received )>;

    /// who gets the frames, by their kind; the sinks must outlive the reader
    struct Sinks
    {
        std::vector<Sink3D*> sinks3d{};
        std::vector<Sink2D*> sinks2d{};
    };

    /// @param lidar where the frames come from; must outlive the reader
    /// @param sinks every sink gets every frame of its kind, in the given order; the lists are fixed from now on
    /// @param timestampSource see TimestampSource; an empty function keeps the time of reception
    /// @throws std::invalid_argument when a sink is a null pointer
    DepthImageReader(DepthImageProvider& lidar, Sinks sinks, TimestampSource timestampSource = {})
            : lidar{lidar}
            , sinks{std::move(sinks)}
            , timestampSource{timestampSource ? std::move(timestampSource) : TimestampSource{keepTimeOfReception}}
    {
        const auto isNull = [](const auto* sink) { return sink == nullptr; };
        if (std::any_of(this->sinks.sinks3d.begin(), this->sinks.sinks3d.end(), isNull)
            || std::any_of(this->sinks.sinks2d.begin(), this->sinks.sinks2d.end(), isNull))
        {
            throw std::invalid_argument{"DepthImageReader: a sink must not be a null pointer"};
        }
    }

    ~DepthImageReader() noexcept
    {
        stop();
    }

    /// start measurement receival thread
    void start(Mode mode)
    {
        rxFuture = std::async(std::launch::async, [this, mode]()
          {
              try
              {
                  for( ; !stopThread.load() ; )
                  {
                      switch (mode)
                      {
                          case Mode::Mode3D:
                              dispatch(lidar.read3d(), sinks.sinks3d);
                              break;
                          case Mode::Mode2D:
                              dispatch(lidar.read2d(), sinks.sinks2d);
                              break;
                          default:
                              break;   // TODO: dual mode
                      }
                      std::this_thread::sleep_for(std::chrono::milliseconds{2});
                  }
              }
              catch (std::exception const & e)
              {
                  failed.store(true);
                  std::cerr << "Exception in depth image reader operation: \n" << e.what() << '\n';
              }
              catch (...)
              {
                  failed.store(true);
                  std::cerr << "Unknown exception in depth image reader operation\n";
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

    /// true when the reading ended with an exception (the stream failed or the recording ended)
    [[nodiscard]] bool failedToRead() const noexcept
    {
        return failed.load();
    }

    DepthImageReader(const DepthImageReader&) = delete;
    DepthImageReader& operator = (const DepthImageReader&) = delete;
    DepthImageReader(DepthImageReader&&) = delete;
    DepthImageReader& operator = (DepthImageReader&&) = delete;

private:
    static io::Timestamp keepTimeOfReception(const io::Timestamp received)
    {
        return received;
    }

    /// gives a frame which was read, if it is a valid one, to every sink
    template < class StatusOrDecoded, class SinkList >
    void dispatch(const StatusOrDecoded& decoded, const SinkList& sinkList) const
    {
        if (!decoded.ok())
        {
            return;
        }
        const auto& [frame, image] = decoded.value();
        const auto timestamp = timestampSource(frame.timestamp());
        for (auto* sink : sinkList)
        {
            sink->consume(frame, image, timestamp);
        }
    }

    DepthImageProvider& lidar;
    const Sinks sinks;
    const TimestampSource timestampSource;
    std::atomic<bool> stopThread{false};
    std::atomic<bool> failed{false};
    std::future<void> rxFuture{};
};

} // namespace lidar_viewer::dev::cyglidar

#endif //LIDAR_VIEWER_DEPTHIMAGEREADER_H
