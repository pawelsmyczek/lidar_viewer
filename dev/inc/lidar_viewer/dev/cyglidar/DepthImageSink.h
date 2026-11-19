#ifndef LIDAR_VIEWER_DEPTHIMAGESINK_H
#define LIDAR_VIEWER_DEPTHIMAGESINK_H

#include "lidar_viewer/dev/cyglidar/CygLidarTypes.h"
#include "lidar_viewer/dev/io/Timestamp.h"

namespace lidar_viewer::dev::cyglidar
{

/// Receives every frame the reader thread reads, with the depth image decoded from it and its timestamp. consume() is called
/// on the reader thread, so it must be quick and must not block; the arguments are valid only during the call, a sink copies
/// what it keeps. Whatever a sink offers to its own consumers it protects by itself.
template < class FrameT, class ImageT >
class DepthImageSink
{
public:
    using Frame = FrameT;
    using Image = ImageT;

    DepthImageSink() = default;
    virtual ~DepthImageSink() = default;

    virtual void consume(const FrameT& frame, const ImageT& image, io::Timestamp timestamp) = 0;

    DepthImageSink(const DepthImageSink&) = delete;
    DepthImageSink& operator = (const DepthImageSink&) = delete;
    DepthImageSink(DepthImageSink&&) = delete;
    DepthImageSink& operator = (DepthImageSink&&) = delete;
};

using Sink3D = DepthImageSink<Frame3D, DepthImage3D>;
using Sink2D = DepthImageSink<Frame2D, DepthImage2D>;

} // namespace lidar_viewer::dev::cyglidar

#endif // LIDAR_VIEWER_DEPTHIMAGESINK_H
