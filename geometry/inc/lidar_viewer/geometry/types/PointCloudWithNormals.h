#ifndef LIDAR_VIEWER_POINTCLOUDWITHNORMALS_H
#define LIDAR_VIEWER_POINTCLOUDWITHNORMALS_H

#include "lidar_viewer/geometry/types/PointCloud.h"

namespace lidar_viewer::geometry::types
{

/// A point cloud and the surface normal at each of its points.
/// A normal is a unit vector pointing to the side of the sensor, stored as a point (a direction, not a
/// position). A point where no reliable normal could be found (an edge, a lone pixel) has the zero
/// vector; such a point is not used for registration against a plane.
struct PointCloudWithNormals
{
    PointCloud3D<float> points;
    /// same size and order as `points`
    PointCloud3D<float> normals;
};

} // namespace lidar_viewer::geometry::types

#endif //LIDAR_VIEWER_POINTCLOUDWITHNORMALS_H
