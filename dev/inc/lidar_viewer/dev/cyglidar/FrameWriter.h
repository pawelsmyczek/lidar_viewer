#ifndef LIDAR_VIEWER_FRAMEWRITER_H
#define LIDAR_VIEWER_FRAMEWRITER_H

#include "lidar_viewer/dev/cyglidar/sinks/Sinks.h"
#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/TimestampFile.h"

#include <atomic>
#include <chrono>
#include <exception>
#include <future>
#include <iostream>
#include <thread>

namespace lidar_viewer::dev::cyglidar
{

/// The thread which records the frames: it takes them from a FrameQueue3D, which the reader thread fills (the queue is also
/// a sink of the reader), and writes each frame to the stream of frames and its timestamp to the timestamp file. All the disk
/// work is here, the reader thread only copies a frame into the queue.
class FrameWriter
{
public:
    /// @param queue where the frames come from; this writer is the only consumer of it; must outlive the writer
    /// @param frames stream the raw frames are written to; must outlive the writer
    /// @param timestamps stream of the timestamp file, see TimestampWriter, whose header is written at once; must outlive
    ///        the writer
    FrameWriter(FrameQueue3D& queue, io::IoStream& frames, io::IoStream& timestamps)
            : queue{queue}
            , frames{frames}
            , timestampWriter{timestamps}
    { }

    ~FrameWriter() noexcept
    {
        stop();
    }

    /// start writer thread
    void start()
    {
        rxFuture = std::async(std::launch::async, [this]() { run(); });
    }

    /// Asks the thread to finish: it writes the frames which are still queued, and then ends. The producer of the queue
    /// should be stopped before, or the thread may not end soon.
    void stop()
    {
        stopRequested.store(true);
        if (rxFuture.valid())
        {
            rxFuture.wait();
        }
    }

    /// true when writing failed; the thread ended then, and the frames which were queued after it are lost (see
    /// FrameQueue3D::dropped() for the ones which did not fit)
    [[nodiscard]] bool failed() const noexcept
    {
        return failedToWrite.load();
    }

    /// how many frames were written
    [[nodiscard]] std::size_t written() const noexcept
    {
        return writtenFrames.load();
    }

    FrameWriter(const FrameWriter&) = delete;
    FrameWriter& operator = (const FrameWriter&) = delete;
    FrameWriter(FrameWriter&&) = delete;
    FrameWriter& operator = (FrameWriter&&) = delete;

private:
    void run()
    {
        using namespace std::chrono_literals;
        try
        {
            for ( ; ; )
            {
                if (const auto* entry = queue.peek(); entry)
                {
                    frames.write(entry->frame.raw(), static_cast<unsigned int>(entry->frame.rawSize()));
                    timestampWriter.write(entry->timestamp);
                    queue.release();
                    writtenFrames.fetch_add(1u);
                }
                else if (stopRequested.load())
                {
                    return;   // nothing queued and asked to stop: done
                }
                else
                {
                    std::this_thread::sleep_for(5ms);
                }
            }
        }
        catch (const std::exception& e)
        {
            failedToWrite.store(true);
            std::cerr << "Failure in frame writer operation: " << e.what() << '\n';
        }
        catch (...)
        {
            failedToWrite.store(true);
            std::cerr << "Unknown failure in frame writer operation\n";
        }
    }

    FrameQueue3D& queue;
    io::IoStream& frames;
    io::TimestampWriter timestampWriter;
    std::atomic<bool> stopRequested{false};
    std::atomic<bool> failedToWrite{false};
    std::atomic<std::size_t> writtenFrames{0u};
    std::future<void> rxFuture{};
};

} // namespace lidar_viewer::dev::cyglidar

#endif //LIDAR_VIEWER_FRAMEWRITER_H
