#ifndef LIDAR_VIEWER_GETDEPTHIMAGETOPOINTCLOUDPROCESSOR_H
#define LIDAR_VIEWER_GETDEPTHIMAGETOPOINTCLOUDPROCESSOR_H

#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/DepthFrameAttributes.h"
#include "lidar_viewer/geometry/types/ScreenRanges.h"
#include "lidar_viewer/linalg/Point.h"
#include "Utilities.h"
#include <cmath>
#include <functional>

namespace lidar_viewer::geometry::functions
{

/// Whether the pixel of the column `x` with the depth `value` is used: its column must be one of the
/// valid columns and its depth within the valid depth range (which leaves out the error codes).
/// @tparam ValueType type of the depth value
template <typename ValueType>
bool isValidDepthPixel(const types::DepthFrameAttributes& attributes, const unsigned int x, const ValueType value)
{
    return x >= attributes.validColumns.first && x <= attributes.validColumns.second
           && value >= attributes.depthRange.first && value <= attributes.depthRange.second;
}

/// Returns a function which converts a depth image to a point cloud, appended to the output. Each pixel with a valid depth
/// becomes a point with a stereographic fisheye lens model: a pixel with the normalised offset `(u, v)` from the principal
/// point (pixels divided by the horizontal and vertical focal length, see DepthFrameAttributes) looks at the angle
/// `theta = 2 * atan(r / 2)`, `r = |(u, v)|`, from the optical axis, and the point lies on that ray at the measured (radial)
/// distance times `depthScale`, mapped to the depth range of the screen. x is right, y up, z forward.
/// @note the returned function keeps references to both arguments, they must outlive it
/// @tparam FrameType container of depth values (row-major, width * height elements) with `empty()`
/// @param depthAtributes frame resolution, valid depth range and field of view
/// @param screenRange target ranges the frame is mapped to
template <typename FrameType>
std::function<void(const FrameType &, types::PointCloud3D<float>& )>
getDepthImageToPointCloudProcessor( const types::DepthFrameAttributes& depthAtributes, const types::ScreenRanges& screenRange)
{
    return [&depthAtributes, &screenRange](const FrameType& frame3d, types::PointCloud3D<float>& pointCloudV)
    {
        using functions::mapValue;

        if(frame3d.empty())
        {
            return ;
        }
        const auto bUpperNormGlFullScreenRangeZ = screenRange.fullRangeZ().second - screenRange.fullRangeZ().first;

        const std::pair<float, float> glRangeZ {static_cast<float>(depthAtributes.depthRange.first),
                                                static_cast<float>(depthAtributes.depthRange.second)};
        const auto aUpperNormGlFullScreenRangeZ = glRangeZ.second - glRangeZ.first;

        const auto zUpperNormScalar = bUpperNormGlFullScreenRangeZ / aUpperNormGlFullScreenRangeZ;

        // stereographic fisheye: r = 2 * f * tan(theta / 2), f in pixels from the vertical field of view
        const auto focalX = static_cast<float>(depthAtributes.focalLengthX());
        const auto focalY = static_cast<float>(depthAtributes.focalLengthY());

        for (auto y = 0u; y < depthAtributes.frameResolution.second; ++y)
        {
            for (auto x = 0u; x < depthAtributes.frameResolution.first; ++x)
            {
                auto elementOfFrame = frame3d[y * depthAtributes.frameResolution.first + x];
                // omit every point not fitting in range, even error frames
                if (!isValidDepthPixel(depthAtributes, x, elementOfFrame))
                {
                    continue;
                }
                // the distance along the ray (the sensor measures radial distance), in the target depth range
                const auto distance = depthAtributes.depthScale
                                      * mapValue(glRangeZ.first, screenRange.fullRangeZ().first,
                                                 zUpperNormScalar, static_cast<float>(elementOfFrame));
                const auto u = (static_cast<float>(x) + .5f) - depthAtributes.principalX;
                const auto v = depthAtributes.principalY - (static_cast<float>(y) + .5f);
                // pixels to the normalised image plane (the focal lengths may differ), where the model is isotropic
                const auto un = u / focalX;
                const auto vn = v / focalY;
                const auto radius = std::sqrt(un * un + vn * vn);
                if (radius < 1e-9f)
                {
                    pointCloudV.emplace_back(linalg::Point3D<float>{{0.f, 0.f, distance}});
                    continue;
                }
                const auto theta = 2.f * std::atan(radius / 2.f);
                const auto sideways = distance * std::sin(theta) / radius;
                pointCloudV.emplace_back(linalg::Point3D<float>{{un * sideways, vn * sideways,
                                                                 distance * std::cos(theta)}});
            }
        }
    };
}

} // namespace lidar_viewer::geometry::functions

#endif //LIDAR_VIEWER_GETDEPTHIMAGETOPOINTCLOUDPROCESSOR_H
