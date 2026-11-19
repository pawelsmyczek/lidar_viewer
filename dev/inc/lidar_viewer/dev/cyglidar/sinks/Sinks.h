#ifndef LIDAR_VIEWER_SINKS_H
#define LIDAR_VIEWER_SINKS_H

#include "lidar_viewer/dev/cyglidar/CygLidarTypes.h"
#include "lidar_viewer/dev/cyglidar/DepthImageSink.h"
#include "lidar_viewer/dev/cyglidar/sinks/LatestImageSink.h"
#include "lidar_viewer/dev/cyglidar/sinks/QueueSink.h"

namespace lidar_viewer::dev::cyglidar
{

/// the newest 3D / 2D depth image, for displays
using LatestImage3D = LatestImageSink<Sink3D>;
using LatestImage2D = LatestImageSink<Sink2D>;

/// every 3D depth image (the last 8 not taken yet), for a consumer which must not miss frames, e.g. SLAM
using DepthImageQueue3D = QueueSink<Sink3D, TimedDepthImage3D, 8u, StoreImage>;
using DepthImageQueue2D = QueueSink<Sink2D, TimedDepthImage2D, 8u, StoreImage>;

/// the raw 3D frames with their timestamps (the last 16, about 1.5 s of slack), for the thread which records them
using FrameQueue3D = QueueSink<Sink3D, RecordedFrame3D, 16u, StoreFrame>;

} // namespace lidar_viewer::dev::cyglidar

#endif // LIDAR_VIEWER_SINKS_H
