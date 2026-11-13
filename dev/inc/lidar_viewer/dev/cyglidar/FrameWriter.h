#ifndef LIDAR_VIEWER_FRAMEWRITER_H
#define LIDAR_VIEWER_FRAMEWRITER_H

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/io/Timestamp.h"
#include "lidar_viewer/dev/io/TimestampFile.h"

#include <atomic>
#include <optional>
#include <ostream>
#include <thread>

namespace lidar_viewer::dev::cyglidar
{

namespace detail
{

/// a frame provider which also tells when a frame was received, like CygLidarD1
template <class FrameProvider>
concept TimestampedFrameProvider = requires(const FrameProvider& provider)
{
    provider.use3dFrameWithTimestamp([](const auto&, io::Timestamp) {});
};

} // namespace detail

template <class FrameProvider>
class FrameWriter
{
public:

    /// @brief ctor
    /// @param lidar reference to lidar
    /// @param ioStream reference to ioStream
    explicit FrameWriter(const FrameProvider& lidar, io::IoStream& ioStream);

    /// @brief ctor which also records the time of every frame: each frame is written once, with one record in the timestamp
    /// file, whose header is written at once
    /// @param lidar reference to lidar, it must provide use3dFrameWithTimestamp()
    /// @param ioStream reference to ioStream the frames are written to
    /// @param timestamps stream of the timestamp file, see TimestampWriter; must outlive the writer
    FrameWriter(const FrameProvider& lidar, io::IoStream& ioStream, std::ostream& timestamps)
        requires detail::TimestampedFrameProvider<FrameProvider>;

    ~FrameWriter() noexcept;

    /// start writer thread
    void start();

    /// stop measurement receival thread
    void stop();

    FrameWriter(const FrameWriter&) = delete;
    FrameWriter& operator = (const FrameWriter&) = delete;
    FrameWriter(FrameWriter&&) = delete;
    FrameWriter& operator = (FrameWriter&&) = delete;

private:
    /// writes the latest frame, and its timestamp when the timestamps are recorded
    void writeLatestFrame();

    const FrameProvider&   lidar;
    io::IoStream&           ioStream;
    std::atomic<bool>   stopThread;
    std::future<void>   rxFuture;
    std::optional<io::TimestampWriter> timestampWriter{};
    io::Timestamp           lastWritten{};   ///< timestamp of the last frame written, only the writer thread uses it
};

template <class FrameProvider>
FrameWriter<FrameProvider>::FrameWriter(const FrameProvider& _lidar, io::IoStream& _ioStream)
        : lidar{_lidar}
        , ioStream{_ioStream}
        , stopThread{false}
        , rxFuture{}
{ }

template <class FrameProvider>
FrameWriter<FrameProvider>::FrameWriter(const FrameProvider& _lidar, io::IoStream& _ioStream, std::ostream& timestamps)
    requires detail::TimestampedFrameProvider<FrameProvider>
        : lidar{_lidar}
        , ioStream{_ioStream}
        , stopThread{false}
        , rxFuture{}
        , timestampWriter{std::in_place, timestamps}
{ }

template <class FrameProvider>
void FrameWriter<FrameProvider>::writeLatestFrame()
{
    if constexpr (detail::TimestampedFrameProvider<FrameProvider>)
    {
        if (timestampWriter)
        {
            lidar.use3dFrameWithTimestamp([this](const auto& frame, io::Timestamp timestamp)
                                          {
                                              if (timestamp == lastWritten || timestamp == io::Timestamp{})
                                              {
                                                  return;   // nothing new: no frame was received since the last one
                                              }
                                              ioStream.write(frame.raw(), frame.rawSize());
                                              timestampWriter->write(timestamp);
                                              lastWritten = timestamp;
                                          });
            return;
        }
    }
    lidar.use3dFrame([this](const auto& frame)
                     {
                         ioStream.write(frame.raw(), frame.rawSize());
                     });
}

template <class FrameProvider>
FrameWriter<FrameProvider>::~FrameWriter() noexcept
{
    stop();
}

template <class FrameProvider>
void FrameWriter<FrameProvider>::start()
{
    rxFuture = std::async([this]()
      {
          using namespace std::chrono_literals;
          using namespace std::string_literals;
          try
          {
              for( ; !stopThread.load() ; )
              {
                  writeLatestFrame();
                  std::this_thread::sleep_for(5ms);
              }
          } catch (const std::exception& e)
          {
              stop();
              std::cerr << "Failure in point cloud writer operation: "s + e.what() << '\n';
              throw ;
          }
      });
}

template <class FrameProvider>
void FrameWriter<FrameProvider>::stop()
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


} // namespace lidar_viewer::dev::cyglidar

#endif //LIDAR_VIEWER_FRAMEWRITER_H
