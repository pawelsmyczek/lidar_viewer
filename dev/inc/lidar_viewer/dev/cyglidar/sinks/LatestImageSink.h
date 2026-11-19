#ifndef LIDAR_VIEWER_LATESTIMAGESINK_H
#define LIDAR_VIEWER_LATESTIMAGESINK_H

#include "lidar_viewer/dev/io/Timestamp.h"

#include <mutex>

namespace lidar_viewer::dev::cyglidar
{

/// Keeps the newest depth image and its timestamp, for readers which want only the latest (a display). A reader gets the
/// image and the timestamp of one frame together, under the lock of the sink, which is held only for a copy on the reader
/// thread's side.
/// @tparam Sink the kind of sink this is, e.g. Sink3D; it says what the image is
template < class Sink >
class LatestImageSink final : public Sink
{
public:
    using Image = typename Sink::Image;
    using Frame = typename Sink::Frame;

    void consume(const Frame&, const Image& image, io::Timestamp timestamp) override
    {
        std::lock_guard lock{mutex};
        latest = image;
        latestTimestamp = timestamp;
    }

    /// Calls the accessor with the newest image and its timestamp, atomically. Before the first frame the image is empty and
    /// the timestamp is the epoch.
    /// @param accessor callable as accessor(const Image&, io::Timestamp)
    template < class Accessor >
    void use(Accessor&& accessor) const
    {
        std::lock_guard lock{mutex};
        accessor(latest, latestTimestamp);
    }

private:
    mutable std::mutex mutex;
    Image latest{};
    io::Timestamp latestTimestamp{};
};

} // namespace lidar_viewer::dev::cyglidar

#endif // LIDAR_VIEWER_LATESTIMAGESINK_H
