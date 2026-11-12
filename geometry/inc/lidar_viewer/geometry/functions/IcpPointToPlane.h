#ifndef LIDAR_VIEWER_ICPPOINTTOPLANE_H
#define LIDAR_VIEWER_ICPPOINTTOPLANE_H

#include "lidar_viewer/geometry/functions/Icp.h"
#include "lidar_viewer/geometry/types/OctreeFromPointCloud.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/SymmetricEigen.h"
#include "lidar_viewer/linalg/Vector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>

namespace lidar_viewer::geometry::functions
{

/// Point-to-plane ICP against any target which can answer "what is the surface nearest to this point": finds the rigid
/// transform which lays the source onto the surface of the target. The error of a pair is `n_t . (R p + t - q)`, so sliding
/// along a flat wall costs nothing. Every iteration moves the source by the estimate, matches points whose normals agree
/// (IcpParams::minNormalDot), solves the linearised 6x6 normal equations along the directions the points determine (see
/// IcpParams::constrainedRatio) and shrinks the matching distance. The linearisation needs a close initial guess.
/// @param sourcePoints the cloud to be moved, in its own frame
/// @param sourceNormals the unit normal of each source point, zero where there is none (same size)
/// @param matcher `matcher(query, maxDistance)` returns the nearest target point within the distance (an optional with the
///        members `point` and `normal`, a unit vector) or nothing; VoxelMap::nearest() fits
/// @param initialGuess the starting estimate
/// @param params settings of the loop; the same as for icp(), with the point-to-plane ones
/// @return the estimate and how the loop ended; `rmse` is the rms distance of the points to the planes after the last step
template <typename Matcher>
inline IcpResult icpPointToPlaneWithMatcher(const types::PointCloud3D<float>& sourcePoints,
                                            const types::PointCloud3D<float>& sourceNormals,
                                            const Matcher& matcher,
                                            const types::Transform3D<double>& initialGuess = {},
                                            const IcpParams& params = {})
{
    using Vec = linalg::Vector3D<double>;
    IcpResult result{initialGuess, std::numeric_limits<double>::infinity(), 0, 0, IcpStatus::MaxIterations};
    if (sourceNormals.size() != sourcePoints.size())
    {
        result.status = IcpStatus::TooFewCorrespondences;
        return result;
    }

    double matchingDistance = params.maxCorrespondenceDistance;
    double previousRmse = std::numeric_limits<double>::infinity();

    for (size_t iteration = 0; iteration < params.maxIterations; ++iteration)
    {
        std::array<std::array<double, 6>, 6> normalMatrix{};   // sum of a * aT
        std::array<double, 6> gradient{};                      // sum of a * r
        double sumSquares = 0.0;
        size_t pairs = 0;

        const auto& rotation = result.transform.rotation();
        for (size_t i = 0; i < sourcePoints.size(); ++i)
        {
            const Vec sourceNormal{linalg::toVector<double>(sourceNormals[i])};
            if (linalg::squaredNorm(sourceNormal) < 0.25)
            {
                continue;   // no normal here
            }
            const auto moved = result.transform(linalg::Point3D<double>{sourcePoints[i]});
            const auto neighbour = matcher(linalg::Point3D<float>{moved}, static_cast<float>(matchingDistance));
            if (!neighbour)
            {
                continue;
            }
            const Vec targetNormal{linalg::toVector<double>(neighbour->normal)};
            if (linalg::squaredNorm(targetNormal) < 0.25
                || linalg::dot(rotation * sourceNormal, targetNormal) < params.minNormalDot)
            {
                continue;
            }

            const Vec p{linalg::toVector<double>(moved)};
            const Vec q{linalg::toVector<double>(neighbour->point)};
            const double residual = linalg::dot(targetNormal, p - q);
            const Vec lever = linalg::cross(p, targetNormal);   // the row of the Jacobian for the rotation
            const std::array<double, 6> row{lever[0], lever[1], lever[2], targetNormal[0], targetNormal[1], targetNormal[2]};
            for (size_t a = 0; a < 6; ++a)
            {
                gradient[a] += row[a] * residual;
                for (size_t b = a; b < 6; ++b)
                {
                    normalMatrix[a][b] += row[a] * row[b];
                }
            }
            sumSquares += residual * residual;
            ++pairs;
        }
        if (params.planarMotion)
        {
            // only the rotation about y (index 1) and the translation along x and z (indices 3 and 5) remain: the
            // other parameters are taken out of the system, so that they get no step
            for (const size_t frozen : {size_t{0}, size_t{2}, size_t{4}})
            {
                gradient[frozen] = 0.0;
                for (size_t other = 0; other < 6; ++other)
                {
                    normalMatrix[std::min(frozen, other)][std::max(frozen, other)] = 0.0;
                }
            }
        }
        result.inliers = pairs;
        if (pairs < params.minCorrespondences)
        {
            result.status = IcpStatus::TooFewCorrespondences;
            return result;
        }

        // the solution of  A x = -g  through the eigen decomposition of A, along the determined directions only
        const auto eigen = linalg::symmetricEigen<6>(normalMatrix);
        const double largest = eigen.values[0];
        if (!(largest > 0.0))
        {
            result.status = IcpStatus::Degenerate;
            return result;
        }
        std::array<double, 6> x{};
        result.eigenvalues = eigen.values;
        result.constrainedDimensions = 0;
        for (size_t k = 0; k < 6; ++k)
        {
            if (eigen.values[k] < params.constrainedRatio * largest)
            {
                continue;
            }
            ++result.constrainedDimensions;
            double along = 0.0;
            for (size_t a = 0; a < 6; ++a) { along += eigen.vectors[k][a] * gradient[a]; }
            const double weight = -along / eigen.values[k];
            for (size_t a = 0; a < 6; ++a) { x[a] += weight * eigen.vectors[k][a]; }
        }

        // the error after the step, from the linearisation: sum (r + a.x)^2 = sum r^2 + 2 x.g + x.A.x
        double quadratic = 0.0;
        double linear = 0.0;
        for (size_t a = 0; a < 6; ++a)
        {
            linear += x[a] * gradient[a];
            for (size_t b = 0; b < 6; ++b)
            {
                quadratic += x[a] * (b >= a ? normalMatrix[a][b] : normalMatrix[b][a]) * x[b];
            }
        }
        result.rmse = std::sqrt(std::max(0.0, sumSquares + 2.0 * linear + quadratic) / static_cast<double>(pairs));

        const Vec turn{std::array<double, 3>{x[0], x[1], x[2]}};
        const Vec shift{std::array<double, 3>{x[3], x[4], x[5]}};
        const double angle = linalg::norm(turn);
        const auto step = types::Transform3D<double>{types::Transform3D<double>::fromAxisAngle(turn, angle).rotation(), shift};
        result.transform = step * result.transform;   // the step moves the already moved source
        result.iterations = iteration + 1;

        if ((angle < params.minStep && linalg::norm(shift) < params.minStep)
            || std::abs(previousRmse - result.rmse) < params.minRmseChange)
        {
            result.status = IcpStatus::Converged;
            return result;
        }
        previousRmse = result.rmse;
        matchingDistance = std::max(params.minCorrespondenceDistance, matchingDistance * params.shrinkFactor);
    }
    return result;
}


/// Point-to-plane ICP against an octree of the target points and the normal of each of them, see
/// icpPointToPlaneWithMatcher() for the method and the results.
/// @param sourcePoints the cloud to be moved, in its own frame
/// @param sourceNormals the unit normal of each source point, zero where there is none (same size)
/// @param target the octree of the target points
/// @param targetNormals the unit normal of each target point, zero where there is none (same size as the target cloud)
/// @param initialGuess the starting estimate
/// @param params settings of the loop
inline IcpResult icpPointToPlane(const types::PointCloud3D<float>& sourcePoints,
                                 const types::PointCloud3D<float>& sourceNormals,
                                 const types::OctreeFromPointCloud<linalg::Point3D<float>>& target,
                                 const types::PointCloud3D<float>& targetNormals,
                                 const types::Transform3D<double>& initialGuess = {},
                                 const IcpParams& params = {})
{
    const auto& targetPoints = target.getPointCloud();
    if (sourceNormals.size() != sourcePoints.size() || targetNormals.size() != targetPoints.size())
    {
        return IcpResult{initialGuess, std::numeric_limits<double>::infinity(), 0, 0, IcpStatus::TooFewCorrespondences};
    }
    struct Match
    {
        linalg::Point3D<float> point;
        linalg::Point3D<float> normal;
    };
    const auto matcher = [&](const linalg::Point3D<float>& query, const float maxDistance) -> std::optional<Match>
    {
        const auto neighbour = target.nearest(query, maxDistance);
        if (!neighbour)
        {
            return std::nullopt;
        }
        return Match{targetPoints[neighbour->index], targetNormals[neighbour->index]};
    };
    return icpPointToPlaneWithMatcher(sourcePoints, sourceNormals, matcher, initialGuess, params);
}

} // namespace lidar_viewer::geometry::functions

#endif //LIDAR_VIEWER_ICPPOINTTOPLANE_H
