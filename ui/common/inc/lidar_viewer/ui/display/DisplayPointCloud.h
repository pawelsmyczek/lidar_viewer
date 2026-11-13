#ifndef LIDAR_VIEWER_DISPLAYPOINTCLOUD_H
#define LIDAR_VIEWER_DISPLAYPOINTCLOUD_H

#include "lidar_viewer/ui/drawing/DrawingFunctions.h"
#include "lidar_viewer/geometry/types/ScreenRanges.h"

namespace lidar_viewer::dev::cyglidar
{

class CygLidarD1;

} // namespace lidar_viewer::dev::cyglidar

namespace lidar_viewer::ui
{

bool displayPointCloud3D(const dev::cyglidar::CygLidarD1* lidar, const lidar_viewer::geometry::types::ScreenRanges& screenRanges,
                         const lidar_viewer::ui::drawing::DrawPointColorFloatArr& ) noexcept;

bool displayPointCloud2D(const dev::cyglidar::CygLidarD1* lidar, lidar_viewer::ui::drawing::DrawPointColorFloatArr&& );


}
#endif // LIDAR_VIEWER_DISPLAYPOINTCLOUD_H
