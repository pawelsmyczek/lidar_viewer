#ifndef LIDAR_VIEWER_ESTIMATERIGIDTRANSFORM_H
#define LIDAR_VIEWER_ESTIMATERIGIDTRANSFORM_H

#include "lidar_viewer/geometry/types/Correspondence.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Static2DMatrix.h"
#include "lidar_viewer/linalg/Svd.h"
#include "lidar_viewer/linalg/Vector.h"

#include <cmath>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <vector>

namespace lidar_viewer::geometry::functions
{

/// Result of the rigid transform estimation.
struct RigidAlignment
{
    /// maps the source points onto the target points
    types::Transform3D<double> transform;
    /// root mean square distance between the transformed source points and their targets
    double rmse;
    /// Singular values of the cross-covariance of the matched points, largest first: a small second value means the points lie
    /// almost on a line, a small third one almost in a plane (the rotation is then weakly determined).
    linalg::Vector3D<double> singularValues;
};

/// Finds the rigid transform (rotation and translation) which best maps matched source points onto their targets in the
/// least squares sense (the Kabsch method): the rotation comes from the SVD of the cross-covariance of the centred points,
/// the translation from the centroids. The arithmetic is done in double. A single correspondence gives a pure translation.
/// @tparam T coordinate type of the clouds
/// @param source the cloud to be moved
/// @param target the cloud to move it onto
/// @param matches pairs of indices into `source` and `target`
/// @return the estimate, or nothing when there are no correspondences
/// @throws std::out_of_range when a correspondence refers to a point which is not in its cloud
template <typename T>
std::optional<RigidAlignment> estimateRigidTransform(const types::PointCloud3D<T>& source,
                                                     const types::PointCloud3D<T>& target,
                                                     const std::vector<types::Correspondence>& matches)
{
    if (matches.empty())
    {
        return std::nullopt;
    }
    const auto sourcePosition = [&source](const types::Correspondence& match)
    {
        return linalg::toVector<double>(source.at(match.source));
    };
    const auto targetPosition = [&target](const types::Correspondence& match)
    {
        return linalg::toVector<double>(target.at(match.target));
    };
    const double count = static_cast<double>(matches.size());

    // centroids of the matched points
    linalg::Vector3D<double> sourceSum;
    linalg::Vector3D<double> targetSum;
    for (const auto& match : matches)
    {
        sourceSum += sourcePosition(match);
        targetSum += targetPosition(match);
    }
    const linalg::Vector3D<double> sourceCentroid = sourceSum / count;
    const linalg::Vector3D<double> targetCentroid = targetSum / count;

    // cross-covariance of the centred points, sum of p * qᵀ
    linalg::Static2DMatrix<double, 3, 3> covariance;
    for (const auto& match : matches)
    {
        covariance = covariance + linalg::outer(sourcePosition(match) - sourceCentroid,
                                                targetPosition(match) - targetCentroid);
    }

    // the rotation closest to the covariance; the sign fix turns a reflection into a rotation
    const auto svd = linalg::Svd3{}(covariance);
    auto signFix = linalg::Static2DMatrix<double, 3, 3>::identity();
    signFix(2, 2) = (svd.v * svd.u.transpose()).determinant() < 0.0 ? -1.0 : 1.0;
    const auto rotation = svd.v * signFix * svd.u.transpose();

    const types::Transform3D<double> rotationOnly{rotation, linalg::Vector3D<double>{}};
    const types::Transform3D<double> transform{rotation, targetCentroid - rotationOnly.rotate(sourceCentroid)};

    double sumOfSquares = 0.0;
    for (const auto& match : matches)
    {
        const auto residual = transform(linalg::Point3D<double>{source.at(match.source)})
                              - linalg::Point3D<double>{target.at(match.target)};
        sumOfSquares += linalg::squaredNorm(residual);
    }
    return RigidAlignment{transform, std::sqrt(sumOfSquares / count), svd.singularValues};
}

/// The same for two clouds whose points correspond by index.
/// @return the estimate, or nothing when the clouds are empty
/// @throws std::invalid_argument when the clouds have different sizes
template <typename T>
std::optional<RigidAlignment> estimateRigidTransform(const types::PointCloud3D<T>& source,
                                                     const types::PointCloud3D<T>& target)
{
    if (source.size() != target.size())
    {
        throw std::invalid_argument{"The clouds must have the same number of points"};
    }
    std::vector<types::Correspondence> matches(source.size());
    for (size_t i = 0; i < matches.size(); ++i)
    {
        matches[i] = {.source = i, .target = i};
    }
    return estimateRigidTransform(source, target, matches);
}

} // namespace lidar_viewer::geometry::functions

#endif //LIDAR_VIEWER_ESTIMATERIGIDTRANSFORM_H
