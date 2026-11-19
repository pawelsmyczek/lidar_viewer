#ifndef LIDAR_VIEWER_DISPLAYPOINTCLOUD_H
#define LIDAR_VIEWER_DISPLAYPOINTCLOUD_H

#include "lidar_viewer/dev/cyglidar/sinks/Sinks.h"
#include "lidar_viewer/ui/drawing/DrawingFunctions.h"
#include "lidar_viewer/geometry/types/ScreenRanges.h"

namespace lidar_viewer::ui
{

bool displayPointCloud3D(const dev::cyglidar::LatestImage3D* latestImage, const lidar_viewer::geometry::types::ScreenRanges& screenRanges,
                         const lidar_viewer::ui::drawing::DrawPointColorFloatArr& ) noexcept;

bool displayPointCloud2D(const dev::cyglidar::LatestImage2D* latestImage, lidar_viewer::ui::drawing::DrawPointColorFloatArr&& );


}
#endif // LIDAR_VIEWER_DISPLAYPOINTCLOUD_H
