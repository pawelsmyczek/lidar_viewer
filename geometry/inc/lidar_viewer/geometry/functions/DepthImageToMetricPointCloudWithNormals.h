#ifndef LIDAR_VIEWER_DEPTHIMAGETOMETRICPOINTCLOUDWITHNORMALS_H
#define LIDAR_VIEWER_DEPTHIMAGETOMETRICPOINTCLOUDWITHNORMALS_H

#include "lidar_viewer/geometry/functions/DepthImageToMetricPointCloud.h"
#include "lidar_viewer/geometry/functions/GetDepthImageToPointCloudProcessor.h"
#include "lidar_viewer/geometry/types/DepthFrameAttributes.h"
#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Static2DMatrix.h"
#include "lidar_viewer/linalg/Svd.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace lidar_viewer::geometry::functions
{

/// Settings of the estimation of the normals, see depthImageToMetricPointCloudWithNormals().
struct NormalParams
{
    /// the neighbourhood of a pixel is the square of the pixels at most this far from it (3: 7 x 7)
    int halfWindow{3};
    /// only neighbours closer than this many pixel spacings (at the distance of the point) are used, which leaves out the other side of a depth jump
    double neighbourRadiusInSpacings{4.5};
    /// ... but the radius is at least this, in metres, so that the neighbourhood of a near point is not too small
    double minNeighbourRadius{0.05};
    /// fewer neighbours than this (the point included) give no normal
    size_t minNeighbours{12};
    /// A neighbourhood is flat when its smallest variance is at most this fraction of the middle one; an
    /// edge, a corner or a line of points has a larger one and gives no normal
    double maxThinness{0.3};
};

/// The same conversion as depthImageToMetricPointCloud(), plus the surface normal at every point: a plane is fitted to the
/// neighbouring pixels which lie close to the point in space, and its normal is turned to the sensor. Points without a flat
/// neighbourhood get the zero normal.
/// @tparam FrameType container of depth values (row-major, width * height elements) with `empty()`
/// @param frame the depth image
/// @param attributes resolution, valid depth range and columns, field of view and depth scale
/// @param params settings of the estimation
/// @return the points of depthImageToMetricPointCloud() and their normals, in the same order
template <typename FrameType>
types::PointCloudWithNormals depthImageToMetricPointCloudWithNormals(const FrameType& frame,
                                                                     const types::DepthFrameAttributes& attributes,
                                                                     const NormalParams& params = {})
{
    types::PointCloudWithNormals result;
    result.points = depthImageToMetricPointCloud(frame, attributes);
    result.normals.assign(result.points.size(), linalg::Point3D<float>{{0.f, 0.f, 0.f}});
    if (frame.empty() || result.points.empty())
    {
        return result;
    }

    const auto width = attributes.frameResolution.first;
    const auto height = attributes.frameResolution.second;
    // the point of every pixel, in the order the conversion produced them (the valid pixels row by row)
    std::vector<int> pointOfPixel(static_cast<size_t>(width) * height, -1);
    int next = 0;
    for (auto y = 0u; y < height; ++y)
    {
        for (auto x = 0u; x < width; ++x)
        {
            if (isValidDepthPixel(attributes, x, frame[y * width + x]))
            {
                pointOfPixel[static_cast<size_t>(y) * width + x] = next++;
            }
        }
    }

    // spacing of the pixels at one metre, from the focal length of the lens model (see the processor)
    const double focal = attributes.focalLengthY();
    const auto& points = result.points;
    std::vector<linalg::Point3D<double>> neighbours;
    neighbours.reserve(static_cast<size_t>(2 * params.halfWindow + 1) * static_cast<size_t>(2 * params.halfWindow + 1));

    for (auto y = 0u; y < height; ++y)
    {
        for (auto x = 0u; x < width; ++x)
        {
            const int centre = pointOfPixel[static_cast<size_t>(y) * width + x];
            if (centre < 0)
            {
                continue;
            }
            const linalg::Point3D<double> c{points[static_cast<size_t>(centre)]};
            const double distance = std::sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
            const double radius = std::max(params.minNeighbourRadius, params.neighbourRadiusInSpacings * distance / focal);

            neighbours.clear();
            for (int dy = -params.halfWindow; dy <= params.halfWindow; ++dy)
            {
                for (int dx = -params.halfWindow; dx <= params.halfWindow; ++dx)
                {
                    const int nx = static_cast<int>(x) + dx;
                    const int ny = static_cast<int>(y) + dy;
                    if (nx < 0 || ny < 0 || nx >= static_cast<int>(width) || ny >= static_cast<int>(height))
                    {
                        continue;
                    }
                    const int index = pointOfPixel[static_cast<size_t>(ny) * width + static_cast<size_t>(nx)];
                    if (index < 0)
                    {
                        continue;
                    }
                    const linalg::Point3D<double> p{points[static_cast<size_t>(index)]};
                    const double ex = p[0] - c[0], ey = p[1] - c[1], ez = p[2] - c[2];
                    if (ex * ex + ey * ey + ez * ez <= radius * radius)
                    {
                        neighbours.push_back(p);
                    }
                }
            }
            if (neighbours.size() < params.minNeighbours)
            {
                continue;
            }

            std::array<double, 3> mean{};
            for (const auto& p : neighbours) { for (size_t k = 0; k < 3; ++k) { mean[k] += p[k]; } }
            for (auto& m : mean) { m /= static_cast<double>(neighbours.size()); }
            std::array<double, 9> covariance{};   // row-major, symmetric
            for (const auto& p : neighbours)
            {
                for (size_t r = 0; r < 3; ++r)
                {
                    for (size_t col = 0; col < 3; ++col)
                    {
                        covariance[r * 3 + col] += (p[r] - mean[r]) * (p[col] - mean[col]);
                    }
                }
            }
            // the covariance is symmetric and positive semi-definite, so its singular values are its
            // eigenvalues and the singular vector of the smallest one is the direction of the normal
            const auto svd = linalg::Svd3{}(linalg::Static2DMatrix<double, 3, 3>{covariance});
            const auto& variance = svd.singularValues;   // largest first
            if (variance[1] <= 0.0 || variance[2] > params.maxThinness * variance[1])
            {
                continue;
            }
            double nx = svd.v(2, 0), ny = svd.v(2, 1), nz = svd.v(2, 2);   // the third column of v
            const double length = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (length < 0.5)
            {
                continue;
            }
            nx /= length; ny /= length; nz /= length;
            if (nx * c[0] + ny * c[1] + nz * c[2] > 0.0)   // towards the sensor, which is at the origin
            {
                nx = -nx; ny = -ny; nz = -nz;
            }
            result.normals[static_cast<size_t>(centre)] = linalg::Point3D<float>{{static_cast<float>(nx), static_cast<float>(ny),
                                                                                  static_cast<float>(nz)}};
        }
    }
    return result;
}

} // namespace lidar_viewer::geometry::functions

#endif //LIDAR_VIEWER_DEPTHIMAGETOMETRICPOINTCLOUDWITHNORMALS_H
