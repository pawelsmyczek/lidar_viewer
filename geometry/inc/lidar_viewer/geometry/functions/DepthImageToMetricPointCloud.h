#ifndef LIDAR_VIEWER_DEPTHIMAGETOMETRICPOINTCLOUD_H
#define LIDAR_VIEWER_DEPTHIMAGETOMETRICPOINTCLOUD_H

#include "lidar_viewer/geometry/functions/GetDepthImageToPointCloudProcessor.h"
#include "lidar_viewer/geometry/types/DepthFrameAttributes.h"
#include "lidar_viewer/geometry/types/MetricScreenRanges.h"
#include "lidar_viewer/geometry/types/PointCloud.h"

namespace lidar_viewer::geometry::functions
{

/// Converts a depth image to a point cloud in metres in the frame of the sensor (x right, y up, z forward) with the lens model
/// of the attributes; pixels outside of the valid range are skipped.
/// @tparam FrameType container of depth values (row-major, width * height elements) with `empty()`
/// @param frame the depth image
/// @param attributes resolution, valid depth range (millimetres) and field of view (degrees)
/// @return the points of the valid pixels, in the order of the pixels
template <typename FrameType>
types::PointCloud3D<float> depthImageToMetricPointCloud(const FrameType& frame,
                                                        const types::DepthFrameAttributes& attributes)
{
    const types::MetricScreenRanges ranges{attributes.depthRange};
    types::PointCloud3D<float> cloud;
    cloud.reserve(attributes.frameResolution.first * attributes.frameResolution.second);
    getDepthImageToPointCloudProcessor<FrameType>(attributes, ranges)(frame, cloud);
    return cloud;
}

} // namespace lidar_viewer::geometry::functions

#endif //LIDAR_VIEWER_DEPTHIMAGETOMETRICPOINTCLOUD_H
