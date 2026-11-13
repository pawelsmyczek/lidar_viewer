#include "lidar_viewer/ui/display/DisplayOctreeFromPointCloud.h"
#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"

#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/geometry/types/Box.h"
#include "lidar_viewer/geometry/types/CygLidarD1DepthFrame.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/OctreeFromPointCloud.h"
#include "lidar_viewer/geometry/functions/Utilities.h"
#include "lidar_viewer/geometry/functions/DownSample.h"
#include "lidar_viewer/geometry/functions/GetDepthImageToPointCloudProcessor.h"

namespace lidar_viewer::ui::display
{

using MapGlFloat3 = std::array<float , 3>;

template <typename CoordType>
using Box3D = lidar_viewer::geometry::types::Box<lidar_viewer::linalg::Point3D<CoordType>>;

bool displayOctreeFromPointCloud(const dev::cyglidar::CygLidarD1* lidar, const geometry::types::ScreenRanges& screenRanges
                                                                , lidar_viewer::ui::drawing::DrawCubeColorFloatArr drawCube
                                                                , lidar_viewer::ui::drawing::DrawPointColorFloatArr drawPoint)
{
    using geometry::types::PointCloud3D;
    using geometry::types::OctreeFromPointCloud;
    using geometry::functions::downSample;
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

    const auto pcDownSampled = downSample(pointCloudV, 0.13);

    for(auto point : pointCloudV)
    {
//        MapGlUByte3 pointColor{255, 255, 255};
//        glColor3ubv( pointColor.data() );
        drawPoint(point, {1.f, 1.f, 1.f});
    }
    if(pcDownSampled.size() <= 1)
    {
        return true;
    }
    OctreeFromPointCloud octree{pointCloudV, 32};

    for(const auto node : octree)
    {
        if(!node)
        {
            break ;
        }
        if(node->isDivided())
        {
            continue;
        }
        const auto bBox = node->getKey();
        MapGlFloat3 rgbValues{
                bBox.lo[2] < .5f ? 2 * bBox.lo[2] : 2 - 2 * bBox.lo[2], // g
                bBox.lo[2] < .5f ? 1 - 2 * bBox.lo[2] : 0.f, // r
                bBox.lo[2] < .5f ? 0.f : 2 * bBox.lo[2] - 1 // b
        };
//        glColor3fv( rgbValues.data() );
        drawCube(node->getKey(), rgbValues);
    }
    return true;
}

} // namespace lidar_viewer::ui::display