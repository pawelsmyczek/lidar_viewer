#ifndef LIDAR_VIEWER_FRAMEWRITER_H
#define LIDAR_VIEWER_FRAMEWRITER_H

#include "lidar_viewer/dev/cyglidar/sinks/Sinks.h"
#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/TimestampFile.h"
#include "lidar_viewer/dev/io/Worker.h"

#include <atomic>
#include <chrono>
#include <thread>

namespace lidar_viewer::dev::cyglidar
{

/// The thread which records the frames: it takes them from a FrameQueue3D, which the reader thread fills (the queue is also
/// a sink of the reader), and writes each frame to the stream of frames and its timestamp to the timestamp file. All the disk
/// work is here, the reader thread only copies a frame into the queue.
class FrameWriter
{
public:
    /// @brief ctor
    /// @param queue where the frames come from; this writer is the only consumer of it; must outlive the writer
    /// @param frames stream the raw frames are written to; must outlive the writer
    /// @param timestamps stream of the timestamp file, see TimestampWriter, whose header is written at once; must outlive
    ///        the writer
    FrameWriter(FrameQueue3D& queue, io::IoStream& frames, io::IoStream& timestamps)
            : queue{queue}
            , frames{frames}
            , timestampWriter{timestamps}
    { }

    /// start writer thread
    void start()
    {
        worker.start();
    }

    /// Asks the thread to finish: it writes the frames which are still queued, and then ends. The producer of the queue
    /// should be stopped before, or the thread may not end soon.
    void stop()
    {
        worker.stop();
    }

    /// true when writing failed; the thread ended then, and the frames which were queued after it are lost (see
    /// FrameQueue3D::dropped() for the ones which did not fit)
    [[nodiscard]] bool failed() const noexcept
    {
        return worker.failed();
    }

    /// how many frames were written
    [[nodiscard]] std::size_t written() const noexcept
    {
        return writtenFrames.load();
    }

    FrameWriter() = delete;
    FrameWriter(const FrameWriter&) = delete;
    FrameWriter& operator = (const FrameWriter&) = delete;
    FrameWriter(FrameWriter&&) = delete;
    FrameWriter& operator = (FrameWriter&&) = delete;

private:
    /// one iteration of the thread: writes a queued frame, or waits a bit when there is none
    void writeOrWait()
    {
        if (const bool success = tryWriteOne();!success)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    /// writes the frames which are still queued, so nothing is lost by stopping
    void writeRemaining()
    {
        while (tryWriteOne())
        { }
    }

    /// writes the oldest queued frame; false when the queue was empty
    bool tryWriteOne()
    {
        const auto* entry = queue.peek();
        if (!entry)
        {
            return false;
        }
        frames.write(entry->frame.raw(), static_cast<unsigned int>(entry->frame.rawSize()));
        timestampWriter.write(entry->timestamp);
        queue.release();
        writtenFrames.fetch_add(1u);
        return true;
    }

    FrameQueue3D& queue;
    io::IoStream& frames;
    io::TimestampWriter timestampWriter;
    std::atomic<std::size_t> writtenFrames{0u};
    io::Worker worker{"FrameWriter", [this] { writeOrWait(); }, [this] { writeRemaining(); }};   // last, see io::Worker
};

} // namespace lidar_viewer::dev::cyglidar

#endif //LIDAR_VIEWER_FRAMEWRITER_H
