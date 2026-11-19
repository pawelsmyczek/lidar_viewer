#ifndef LIDAR_VIEWER_QUEUESINK_H
#define LIDAR_VIEWER_QUEUESINK_H

#include "lidar_viewer/dev/io/CircularBuffer.h"
#include "lidar_viewer/dev/io/Timestamp.h"

#include <atomic>
#include <cstddef>
#include <optional>

namespace lidar_viewer::dev::cyglidar
{

/// what a queue entry keeps of a frame: the depth image and its timestamp
struct StoreImage
{
    template < class Entry, class Frame, class Image >
    void operator () (Entry& entry, const Frame&, const Image& image, io::Timestamp timestamp) const
    {
        entry.image = image;
        entry.timestamp = timestamp;
    }
};

/// the raw frame and its timestamp (for recording)
struct StoreFrame
{
    template < class Entry, class Frame, class Image >
    void operator () (Entry& entry, const Frame& frame, const Image&, io::Timestamp timestamp) const
    {
        entry.frame = frame;
        entry.timestamp = timestamp;
    }
};

/// Queues what it is given, for one consumer thread which must not miss frames: it holds the last `Capacity` entries it was
/// not asked for yet. consume() runs on the reader thread and only copies into a free slot, with no lock and no allocation;
/// when the queue is full the new frame is dropped (and counted), so a slow consumer never delays the reader.
/// @tparam Sink the kind of sink this is, e.g. Sink3D
/// @tparam Entry what a slot holds, default constructible
/// @tparam Capacity how many entries can wait in the queue
/// @tparam Store decides what of the frame goes into an entry, see StoreImage and StoreFrame
template < class Sink, class Entry, std::size_t Capacity, class Store = StoreImage >
class QueueSink final : public Sink
{
public:
    using Image = typename Sink::Image;
    using Frame = typename Sink::Frame;

    void consume(const Frame& frame, const Image& image, io::Timestamp timestamp) override
    {
        if (auto* slot = queue.getCurrentWrite(); slot)
        {
            Store{}(*slot, frame, image, timestamp);
            queue.publishWrite();
        }
        else
        {
            droppedFrames.fetch_add(1u, std::memory_order_relaxed);
        }
    }

    // The consumer side. One thread only: the queue is single consumer.

    /// the oldest entry which was not released yet, in place, or nullptr when the queue is empty; valid until release()
    [[nodiscard]] const Entry* peek() const
    {
        return queue.getCurrentRead();
    }

    /// the entry returned by peek() is not needed any more, its slot may be reused
    void release()
    {
        queue.publishRead();
    }

    /// takes the oldest entry out of the queue (a copy), or nothing when it is empty
    [[nodiscard]] std::optional<Entry> pop()
    {
        return queue.pop();
    }

    /// how many frames did not fit into the queue since the start
    [[nodiscard]] std::size_t dropped() const noexcept
    {
        return droppedFrames.load(std::memory_order_relaxed);
    }

    [[nodiscard]] static constexpr std::size_t capacity() noexcept
    {
        return Capacity;
    }

private:
    io::CircularBuffer<Entry, Capacity + 1u> queue{};   // one slot of the ring is kept free
    std::atomic<std::size_t> droppedFrames{0u};
};

} // namespace lidar_viewer::dev::cyglidar

#endif // LIDAR_VIEWER_QUEUESINK_H
