#ifndef LIDAR_VIEWER_ICP_H
#define LIDAR_VIEWER_ICP_H

#include "lidar_viewer/geometry/functions/EstimateRigidTransform.h"
#include "lidar_viewer/geometry/functions/TransformPointCloud.h"
#include "lidar_viewer/geometry/types/Correspondence.h"
#include "lidar_viewer/geometry/types/OctreeFromPointCloud.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace lidar_viewer::geometry::functions
{

/// Settings of the point-to-point ICP, see icp().
struct IcpParams
{
    /// iterations after which the loop stops without having converged
    size_t maxIterations{30};
    /// in the first iteration a source point is matched only with target points closer than this
    double maxCorrespondenceDistance{0.5};
    /// factor by which the matching distance shrinks after every iteration
    double shrinkFactor{0.7};
    /// the matching distance does not shrink below this
    double minCorrespondenceDistance{0.05};
    /// converged when the last step moved by less than this: rotation in radians and translation in
    /// the units of the clouds, both of them
    double minStep{1e-6};
    /// converged when the root mean square error changed by less than this in one iteration
    double minRmseChange{1e-9};
    /// fewer matched pairs than this make the alignment unreliable, the loop stops
    size_t minCorrespondences{30};
    /// the points are degenerate (on a line) when the second singular value of their cross-covariance is below this fraction of the first
    double minSingularValueRatio{1e-6};
    /// point-to-plane only: a pair is used when the dot product of the unit normals is at least this (0.8: about 37 degrees)
    double minNormalDot{0.8};
    /// point-to-plane only: a direction of motion is determined when its eigenvalue is at least this fraction of the largest;
    /// the step is not made along the others, so an undetermined motion stays at zero instead of being decided by noise
    double constrainedRatio{0.02};
    /// point-to-plane only: the sensor moves only in the horizontal plane (a tripod, a turntable, a robot): only the rotation
    /// about y and the translation along x and z of the target frame are estimated; wrong for a sensor which is carried about
    bool planarMotion{false};
};

/// How the ICP loop ended.
enum class IcpStatus
{
    Converged,              ///< the step or the error stopped changing
    MaxIterations,          ///< still changing after IcpParams::maxIterations
    TooFewCorrespondences,  ///< fewer than IcpParams::minCorrespondences pairs were found
    Degenerate              ///< the matched points do not determine the rotation (e.g. all on a line)
};

/// Result of icp().
struct IcpResult
{
    /// maps the source cloud onto the target cloud; the initial guess when nothing could be done
    types::Transform3D<double> transform;
    /// root mean square distance of the matched pairs after the last step, infinity when no step was made
    double rmse;
    /// number of alignment steps made
    size_t iterations;
    /// number of matched pairs in the last iteration
    size_t inliers;
    IcpStatus status;
    /// point-to-plane only: eigenvalues of the 6x6 system (rotation about x, y, z, translation along
    /// x, y, z, mixed), largest first; a small one means that a motion is not determined by the points
    std::array<double, 6> eigenvalues{};
    /// point-to-plane only: how many of the 6 directions of motion the points determine
    size_t constrainedDimensions{6};
};

namespace detail
{

/// the angle in radians of a rotation matrix: `acos((trace - 1) / 2)`
inline double rotationAngle(const linalg::Static2DMatrix<double, 3, 3>& rotation)
{
    const double cosine = (rotation(0, 0) + rotation(1, 1) + rotation(2, 2) - 1.0) / 2.0;
    return std::acos(std::clamp(cosine, -1.0, 1.0));
}

} // namespace detail

/// Point-to-point ICP: finds the rigid transform which lays the source cloud onto the target. Every iteration moves the source
/// by the estimate, matches each point with its nearest target point within the matching distance, composes the best
/// alignment of the pairs (estimateRigidTransform) onto the estimate and shrinks the distance. It stops when the step and
/// the error settle, when too few pairs are found or they are degenerate, or at the maximum number of iterations.
/// Only a local fit is found: the initial guess must be close.
/// @tparam T coordinate type of the clouds
/// @param source the cloud to be moved, in its own frame
/// @param target the octree of the cloud to move it onto
/// @param initialGuess the starting estimate, e.g. the previous pose or a predicted motion
/// @param params settings of the loop
/// @return the estimate and how the loop ended; the estimate is the last valid one, so it is the
///         initial guess when the first iteration could not make a step
template <typename T>
IcpResult icp(const types::PointCloud3D<T>& source,
              const types::OctreeFromPointCloud<linalg::Point3D<T>>& target,
              const types::Transform3D<double>& initialGuess = {},
              const IcpParams& params = {})
{
    const auto& targetCloud = target.getPointCloud();
    IcpResult result{initialGuess, std::numeric_limits<double>::infinity(), 0, 0, IcpStatus::MaxIterations};
    double matchingDistance = params.maxCorrespondenceDistance;
    double previousRmse = std::numeric_limits<double>::infinity();

    for (size_t iteration = 0; iteration < params.maxIterations; ++iteration)
    {
        const auto moved = transformPointCloud(source, result.transform);

        std::vector<types::Correspondence> matches;
        matches.reserve(moved.size());
        for (size_t i = 0; i < moved.size(); ++i)
        {
            if (const auto neighbour = target.nearest(moved[i], static_cast<T>(matchingDistance)))
            {
                matches.push_back({i, neighbour->index, static_cast<double>(neighbour->distance)});
            }
        }
        result.inliers = matches.size();
        if (matches.empty() || matches.size() < params.minCorrespondences)
        {
            result.status = IcpStatus::TooFewCorrespondences;
            return result;
        }

        const auto alignment = estimateRigidTransform(moved, targetCloud, matches);
        const auto& singular = alignment->singularValues;
        if (singular[0] <= 0.0 || singular[1] < params.minSingularValueRatio * singular[0])
        {
            result.status = IcpStatus::Degenerate;
            return result;
        }

        // the step maps the moved source onto the target, so it goes on top of the estimate
        result.transform = alignment->transform * result.transform;
        result.rmse = alignment->rmse;
        result.iterations = iteration + 1;

        const double rotationStep = detail::rotationAngle(alignment->transform.rotation());
        const double translationStep = linalg::norm(alignment->transform.translation());
        if ((rotationStep < params.minStep && translationStep < params.minStep)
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

} // namespace lidar_viewer::geometry::functions

#endif //LIDAR_VIEWER_ICP_H
