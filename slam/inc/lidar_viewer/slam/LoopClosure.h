#ifndef LIDAR_VIEWER_LOOPCLOSURE_H
#define LIDAR_VIEWER_LOOPCLOSURE_H

#include "lidar_viewer/geometry/functions/Icp.h"
#include "lidar_viewer/geometry/functions/IcpPointToPlane.h"
#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/geometry/types/VoxelMap.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"
#include "lidar_viewer/slam/PoseGraph.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace lidar_viewer::slam
{

/// A moment of the path which is kept for finding loops: the pose the sensor was estimated to have, and the scan.
struct Keyframe
{
    /// the index of the frame in the recording, to find the keyframe again
    std::size_t frame{0};
    /// the estimated pose of the sensor in the frame of the map
    geometry::types::Transform3D<double> pose;
    /// the points in the frame of the sensor and their normals (usually every other point, to save memory and time)
    geometry::types::PointCloudWithNormals scan;
};

/// Settings of the search for loops and of the correction.
struct LoopClosureParams
{
    /// a loop is looked for between two keyframes only when at least this many keyframes lie between them in the path
    std::size_t minSeparation{40};
    /// ... and only when their estimated poses are closer than this, metres, ...
    double maxDistance{1.0};
    /// ... and turned against each other by less than this, radians (the scans must see the same thing)
    double maxAngle{1.05};
    /// the scan of a keyframe is registered with the local map of the keyframes up to this many steps either side of a candidate
    std::size_t submapRadius{4};
    /// at most this many candidates are tried for a keyframe (the nearest ones which are not neighbours of each other)
    std::size_t candidatesPerKeyframe{2};
    /// only every n-th keyframe is checked for a loop
    std::size_t checkEvery{2};
    /// A registration is a loop when its rms distance to the planes is at most this (metres), enough points found a partner,
    /// ICP converged, and the result is within `maxCorrection` and `maxCorrectionAngle` of the estimate
    double maxResidual{0.02};
    double minOverlap{0.5};
    double maxCorrection{0.8};
    double maxCorrectionAngle{0.6};
    /// the registration: starts far, as the estimate has drifted; the voxels of the local map
    geometry::functions::IcpParams icp{.maxIterations = 40,
                                       .maxCorrespondenceDistance = 0.4,
                                       .shrinkFactor = 0.7,
                                       .minCorrespondenceDistance = 0.075,
                                       .minStep = 1e-5,
                                       .minRmseChange = 1e-6,
                                       .minCorrespondences = 100,
                                       .minSingularValueRatio = 1e-6,
                                       .minNormalDot = 0.8,
                                       .constrainedRatio = 0.005};
    double voxelSize{0.05};
    /// standard deviations of the motion between two keyframes and of a loop, the weights in the pose graph (metres, radians)
    double stepTranslationSigma{0.01};
    double stepRotationSigma{0.005};
    double loopTranslationSigma{0.03};
    double loopRotationSigma{0.01};
};

/// A loop which was found: the sensor came back to a place it had seen.
struct LoopClosure
{
    std::size_t from{0};     ///< the keyframe which was there first
    std::size_t to{0};       ///< the keyframe which came back (later in the path)
    /// the pose of `to` in the frame of `from`, from the registration of its scan with the local map around `from`
    geometry::types::Transform3D<double> measurement;
    double rmse{0.0};        ///< metres, of the registration
    double overlap{0.0};     ///< share of the points which found a partner
    /// how far the registration moved the estimate: translation in metres, rotation in radians
    double correction{0.0};
    double correctionAngle{0.0};
};

namespace detail
{

inline double angleBetween(const geometry::types::Transform3D<double>& a, const geometry::types::Transform3D<double>& b)
{
    return linalg::norm(logRotation(a.rotation().transpose() * b.rotation()));
}

} // namespace detail

/// Finds where the path comes back to a place it has been: a keyframe is registered (point-to-plane ICP) with the local map
/// around earlier keyframes which are far back in the path and close and similarly turned; a good fit is a loop.
/// @param keyframes the keyframes in the order of the path
/// @param params settings
/// @return the loops, in the order of their later keyframe
inline std::vector<LoopClosure> findLoopClosures(const std::vector<Keyframe>& keyframes, const LoopClosureParams& params = {})
{
    std::vector<LoopClosure> loops;
    const std::size_t count = keyframes.size();
    if (count <= params.minSeparation)
    {
        return loops;
    }
    for (std::size_t i = params.minSeparation; i < count; i += std::max<std::size_t>(params.checkEvery, 1))
    {
        // the candidates: close and similarly turned, nearest first; two neighbours are not both tried
        struct Candidate { std::size_t index; double distance; };
        std::vector<Candidate> candidates;
        for (std::size_t j = 0; j + params.minSeparation <= i; ++j)
        {
            const double distance = linalg::norm(keyframes[i].pose.translation() - keyframes[j].pose.translation());
            if (distance < params.maxDistance && detail::angleBetween(keyframes[i].pose, keyframes[j].pose) < params.maxAngle)
            {
                candidates.push_back({j, distance});
            }
        }
        std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b) { return a.distance < b.distance; });
        std::vector<std::size_t> tried;
        for (const auto& candidate : candidates)
        {
            if (tried.size() >= params.candidatesPerKeyframe)
            {
                break;
            }
            if (std::any_of(tried.begin(), tried.end(), [&](const std::size_t other)
                            { return (other > candidate.index ? other - candidate.index : candidate.index - other) <= params.submapRadius; }))
            {
                continue;
            }
            tried.push_back(candidate.index);

            // the local map around the candidate, in the frame of the candidate
            geometry::types::VoxelMapParams mapParams;
            mapParams.voxelSize = params.voxelSize;
            mapParams.minCount = 2;
            geometry::types::VoxelMap submap{mapParams};
            const std::size_t first = candidate.index > params.submapRadius ? candidate.index - params.submapRadius : 0;
            const std::size_t last = std::min(candidate.index + params.submapRadius, count - 1);
            const auto inverse = keyframes[candidate.index].pose.inverse();
            for (std::size_t k = first; k <= last; ++k)
            {
                submap.insert(keyframes[k].scan, inverse * keyframes[k].pose);
            }

            const auto guess = inverse * keyframes[i].pose;   // the pose of the keyframe in the frame of the candidate, as estimated
            const auto result = geometry::functions::icpPointToPlaneWithMatcher(
                    keyframes[i].scan.points, keyframes[i].scan.normals,
                    [&submap](const linalg::Point3D<float>& query, const float maxDistance) { return submap.nearest(query, maxDistance); },
                    guess, params.icp);

            const bool usable = result.status == geometry::functions::IcpStatus::Converged
                                || result.status == geometry::functions::IcpStatus::MaxIterations;
            const double overlap = keyframes[i].scan.points.empty()
                                   ? 0.0
                                   : static_cast<double>(result.inliers) / static_cast<double>(keyframes[i].scan.points.size());
            const double moved = linalg::norm(result.transform.translation() - guess.translation());
            const double turned = detail::angleBetween(result.transform, guess);
            if (usable && result.rmse <= params.maxResidual && overlap >= params.minOverlap
                && moved <= params.maxCorrection && turned <= params.maxCorrectionAngle)
            {
                loops.push_back({candidate.index, i, result.transform, result.rmse, overlap, moved, turned});
            }
        }
    }
    return loops;
}

/// What closeLoops() found and did.
struct LoopClosureResult
{
    /// the corrected pose of each keyframe, in the order of the keyframes
    std::vector<geometry::types::Transform3D<double>> poses;
    /// the loops which were used
    std::vector<LoopClosure> loops;
    PoseGraphResult graph;
};

/// Corrects the keyframe poses: the motions between consecutive keyframes and the loops form a pose graph, which is optimised (see PoseGraph).
/// @param keyframes the keyframes in the order of the path
/// @param loops the loops, from findLoopClosures()
/// @param params the weights of the edges
inline LoopClosureResult closeLoops(const std::vector<Keyframe>& keyframes, const std::vector<LoopClosure>& loops,
                                    const LoopClosureParams& params = {})
{
    LoopClosureResult result;
    result.loops = loops;
    PoseGraph graph;
    for (const auto& keyframe : keyframes) { graph.addNode(keyframe.pose); }
    for (std::size_t k = 0; k + 1 < keyframes.size(); ++k)
    {
        graph.addEdge({k, k + 1, keyframes[k].pose.inverse() * keyframes[k + 1].pose,
                       params.stepTranslationSigma, params.stepRotationSigma});
    }
    for (const auto& loop : loops)
    {
        graph.addEdge({loop.from, loop.to, loop.measurement, params.loopTranslationSigma, params.loopRotationSigma});
    }
    result.graph = graph.optimise();
    result.poses = graph.poses();
    return result;
}

/// The correction of a frame between two keyframes: the corrections of the two blended by its position between them.
/// @param before the correction at the earlier keyframe
/// @param after the correction at the later keyframe
/// @param fraction 0 at the earlier keyframe, 1 at the later one
inline geometry::types::Transform3D<double> blendCorrections(const geometry::types::Transform3D<double>& before,
                                                             const geometry::types::Transform3D<double>& after,
                                                             const double fraction)
{
    using Transform = geometry::types::Transform3D<double>;
    const double f = std::clamp(fraction, 0.0, 1.0);
    const auto turn = logRotation(before.rotation().transpose() * after.rotation());
    const auto rotation = before.rotation() * Transform::fromAxisAngle(turn, f * linalg::norm(turn)).rotation();
    return Transform{rotation, before.translation() * (1.0 - f) + after.translation() * f};
}

} // namespace lidar_viewer::slam

#endif //LIDAR_VIEWER_LOOPCLOSURE_H
