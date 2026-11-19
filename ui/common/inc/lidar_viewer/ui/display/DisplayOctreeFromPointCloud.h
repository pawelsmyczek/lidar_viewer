#ifndef LIDAR_VIEWER_DISPLAYOCTREEFROMPOINTCLOUD_H
#define LIDAR_VIEWER_DISPLAYOCTREEFROMPOINTCLOUD_H

#include "lidar_viewer/dev/cyglidar/sinks/Sinks.h"
#include "lidar_viewer/ui/drawing/DrawingFunctions.h"
#include "lidar_viewer/geometry/types/ScreenRanges.h"

namespace lidar_viewer::ui::display
{

bool displayOctreeFromPointCloud(const dev::cyglidar::LatestImage3D* latestImage, const lidar_viewer::geometry::types::ScreenRanges& screenRanges
        , lidar_viewer::ui::drawing::DrawCubeColorFloatArr
        , lidar_viewer::ui::drawing::DrawPointColorFloatArr );

} // namespace lidar_viewer::ui::display

#endif //LIDAR_VIEWER_DISPLAYOCTREEFROMPOINTCLOUD_H
