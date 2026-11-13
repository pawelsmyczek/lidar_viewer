#include "lidar_viewer/ui/display/DisplayPointCloud.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/geometry/types/CygLidarD1DepthFrame.h"
#include "lidar_viewer/geometry/types/ScreenRanges.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/functions/Utilities.h"
#include "lidar_viewer/geometry/functions/GetDepthImageToPointCloudProcessor.h"

using MapGlFloat3 = std::array<float, 3>;

namespace lidar_viewer::ui
{

bool displayPointCloud3D(const dev::cyglidar::CygLidarD1* lidar, const geometry::types::ScreenRanges& screenRanges,
                         const lidar_viewer::ui::drawing::DrawPointColorFloatArr & drawPoint) noexcept
{
    using geometry::types::PointCloud3D;
    using geometry::functions::calculateBoundingBoxFromPointCloud;
    using geometry::functions::getDepthImageToPointCloudProcessor;
    using DepthImage3D = dev::cyglidar::CygLidarD1::DepthImage3D;
    if(!lidar)
    {
        return false;
    }
    if(lidar->failedToRead())
    {
        return false;
    }

    constexpr const auto& depthFrameAttributes = geometry::types::CygLidarD1DepthFrame;
    static_assert(depthFrameAttributes.frameResolution == dev::cyglidar::CygLidarD1::get3dFrameWindow());

    auto conversionFunction = getDepthImageToPointCloudProcessor<DepthImage3D>(depthFrameAttributes, screenRanges);
    PointCloud3D<float> pointCloudV;
    lidar->use3dDepthImageWithArgs(conversionFunction, pointCloudV);

    for(auto point : pointCloudV)
    {
        MapGlFloat3 rgbValues{
                point[2] < .5f ? 2 * point[2] : 2 - 2 * point[2],   // g
                point[2] < .5f ? 1 - 2 * point[2] : .0f,            // r
                point[2] < .5f ? .0f : 2 * point[2] - 1             // b
        };
        drawPoint(point, rgbValues);
    }
    return true;
}

bool displayPointCloud2D(const dev::cyglidar::CygLidarD1* lidar, lidar_viewer::ui::drawing::DrawPointColorFloatArr && )
{

    if(!lidar)
    {
        return false;
    }
    lidar->use2dDepthImage([]([[maybe_unused]]const auto& pointCloud)
       {
           // TODO
       });
    return true;
}

}
