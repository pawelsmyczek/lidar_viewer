#ifndef LIDAR_VIEWER_LIDARMAPPER_H
#define LIDAR_VIEWER_LIDARMAPPER_H

#include "lidar_viewer/geometry/functions/Icp.h"
#include "lidar_viewer/geometry/functions/IcpPointToPlane.h"
#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/geometry/types/VoxelMap.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"
#include "lidar_viewer/slam/LidarOdometry.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <limits>
#include <vector>

namespace lidar_viewer::slam
{

/// Settings of LidarMapper. The limits are first guesses for the CygLidar D1 indoors: tune them on recordings.
struct MapperParams
{
    /// The map: voxels of 5 cm (the best of 1.5-10 cm on a recording of a full turn); a voxel counts after two observations.
    geometry::types::VoxelMapParams map{.voxelSize = 0.05,
                                        .maxCount = 50,
                                        .minCount = 2,
                                        .minNormalConsistency = 0.85,
                                        .shadowRatio = 3.0};
    /// Matching distance of a scan point with the map; small, as the sensor moves little between scans (at least 1.5 voxels).
    geometry::functions::IcpParams icp{.maxIterations = 30,
                                       .maxCorrespondenceDistance = 0.1,
                                       .shrinkFactor = 0.7,
                                       .minCorrespondenceDistance = 0.02,
                                       .minStep = 1e-5,
                                       .minRmseChange = 1e-6,
                                       .minCorrespondences = 100,
                                       .minSingularValueRatio = 1e-6,
                                       .minNormalDot = 0.8,
                                       // A direction of motion whose eigenvalue is below this share of the largest is not moved.
                                       // Measured on a recording of an exact turn (a 360 degree turn on a circle of 29.5 cm radius):
                                       // 0.02 froze the weak direction made of a sideways shift and a turn, so only 345 degrees
                                       // of 360 were found (302 with 2 cm voxels); from 0.005 down the whole turn is found. The
                                       // vertical direction, the weakest in a room of vertical walls, is then less held back and
                                       // wanders by about 0.35 m over the turn (0.12 m with 0.02).
                                       .constrainedRatio = 0.005};
    /// Scans within this many seconds of the first one are ignored: the D1 depth takes several seconds to settle.
    double warmupSeconds{0.0};
    /// scans with fewer points with a normal are ignored
    std::size_t minPoints{300};
    /// the registration uses every n-th point which has a normal (the map gets all of them); 1: all
    std::size_t subsample{2};
    /// a registration is accepted only if the root mean square distance of the matched points to the planes, in metres, is not larger
    double maxResidual{0.02};
    /// ... and if at least this share of the points used found a partner in the map (0 to 1)
    double minOverlap{0.3};
    /// ... and if the sensor moved no faster than this, in metres per second
    double maxSpeed{1.0};
    /// ... and turned no faster than this, in degrees per second
    double maxTurnRate{180.0};
    /// After this many rejected scans in a row, partners are searched within `widenedMatchingDistance`; 0: never.
    std::size_t widenAfterRejections{3};
    double widenedMatchingDistance{0.3};
    /// only every n-th accepted scan is added to the map (1: all); a still sensor then does not keep rewriting it
    std::size_t insertEvery{1};
};

/// The result of one scan.
struct MapperStep
{
    StepOutcome outcome{StepOutcome::SkippedSparse};
    /// true when the scan was registered with the map (ICP ran), whether it was accepted or not
    bool registered{false};
    /// the result of ICP, meaningful only when `registered`; its transform is the pose of the sensor in the map
    geometry::functions::IcpResult icp{geometry::types::Transform3D<double>{}, std::numeric_limits<double>::infinity(), 0, 0,
                                       geometry::functions::IcpStatus::TooFewCorrespondences};
    /// seconds since the last accepted scan
    double seconds{0.0};
    /// speed in metres per second and turn rate in degrees per second implied by the registration, when `registered`
    double speed{0.0};
    double turnRate{0.0};
    /// how many points of the scan were used for the registration
    std::size_t used{0};
    /// how many points were added to the map (0 when the scan was not accepted)
    std::size_t inserted{0};
    /// the registration looked for partners within the widened distance (see MapperParams::widenAfterRejections)
    bool widened{false};
};

/// Builds a map while following the sensor: each scan is registered (point-to-plane ICP) with a geometry::types::VoxelMap
/// of everything seen so far, which gives the pose in the frame of the first scan, and an accepted scan is added at that pose.
/// A scan failing the checks is dropped. There is no IMU: the previous pose is the starting guess. update() is for one thread.
class LidarMapper
{
public:
    explicit LidarMapper(MapperParams params = {})
        : parameters{params}
        , voxelMap{params.map}
    {}

    /// Registers a scan with the map and, when the result is believable, updates the pose and adds the scan to the map.
    /// @param scan the points in metres in the frame of the sensor and the normal of each, zero where there is none
    /// @param timestamp when the scan was received; it must increase from scan to scan
    /// @return what became of the scan
    MapperStep update(const geometry::types::PointCloudWithNormals& scan, const Timestamp timestamp)
    {
        MapperStep step;
        if (!started)
        {
            started = true;
            startTimestamp = timestamp;
        }
        if (parameters.warmupSeconds > 0.0
            && std::chrono::duration<double>(timestamp - startTimestamp).count() < parameters.warmupSeconds)
        {
            step.outcome = StepOutcome::WarmingUp;
            return finish(step);
        }

        // the points used for the registration: every n-th one which has a normal
        geometry::types::PointCloud3D<float> points;
        geometry::types::PointCloud3D<float> normals;
        std::size_t withNormal = 0;
        const std::size_t count = std::min(scan.points.size(), scan.normals.size());
        const std::size_t every = std::max<std::size_t>(parameters.subsample, 1);
        for (std::size_t i = 0; i < count; ++i)
        {
            const auto& n = scan.normals[i];
            if (n[0] == 0.f && n[1] == 0.f && n[2] == 0.f)
            {
                continue;
            }
            if (withNormal++ % every == 0)
            {
                points.push_back(scan.points[i]);
                normals.push_back(n);
            }
        }
        step.used = points.size();
        if (withNormal < parameters.minPoints)
        {
            step.outcome = StepOutcome::SkippedSparse;
            return finish(step);
        }
        if (!haveFirst)
        {
            step.outcome = StepOutcome::First;
            step.inserted = voxelMap.insert(scan, currentPose);
            haveFirst = true;
            lastAcceptedTimestamp = timestamp;
            path.push_back({timestamp, currentPose, false});
            return finish(step);
        }
        step.seconds = std::chrono::duration<double>(timestamp - lastAcceptedTimestamp).count();
        if (step.seconds <= 0.0)
        {
            step.outcome = StepOutcome::BadTimestamp;
            return finish(step);
        }

        auto icpParams = parameters.icp;
        // The error of a pair is the distance of the point to the plane of the partner, so it does not matter
        // where on the surface the partner is; but the partner is the mean of a voxel, which lies up to about a
        // voxel from the point. A matching distance below that would leave out most of the points of a flat wall.
        icpParams.minCorrespondenceDistance = std::max(icpParams.minCorrespondenceDistance, 1.5 * parameters.map.voxelSize);
        icpParams.maxCorrespondenceDistance = std::max(icpParams.maxCorrespondenceDistance, icpParams.minCorrespondenceDistance);
        if (parameters.widenAfterRejections != 0 && consecutiveRejections >= parameters.widenAfterRejections)
        {
            icpParams.maxCorrespondenceDistance = std::max(icpParams.maxCorrespondenceDistance, parameters.widenedMatchingDistance);
            step.widened = true;
        }
        step.registered = true;
        step.icp = geometry::functions::icpPointToPlaneWithMatcher(
                points, normals,
                [this](const linalg::Point3D<float>& query, const float maxDistance) { return voxelMap.nearest(query, maxDistance); },
                currentPose, icpParams);

        const auto motion = currentPose.inverse() * step.icp.transform;   // how the sensor moved since the last accepted scan
        step.speed = linalg::norm(motion.translation()) / step.seconds;
        step.turnRate = geometry::functions::detail::rotationAngle(motion.rotation()) * 180.0 / Pi / step.seconds;
        const double overlap = points.empty() ? 0.0 : static_cast<double>(step.icp.inliers) / static_cast<double>(points.size());
        const bool icpUsable = step.icp.status == geometry::functions::IcpStatus::Converged
                               || step.icp.status == geometry::functions::IcpStatus::MaxIterations;
        if (!icpUsable)
        {
            step.outcome = StepOutcome::RejectedIcp;
        }
        else if (step.icp.rmse > parameters.maxResidual)
        {
            step.outcome = StepOutcome::RejectedResidual;
        }
        else if (overlap < parameters.minOverlap)
        {
            step.outcome = StepOutcome::RejectedOverlap;
        }
        else if (step.speed > parameters.maxSpeed || step.turnRate > parameters.maxTurnRate)
        {
            step.outcome = StepOutcome::RejectedMotion;
        }
        else
        {
            step.outcome = StepOutcome::Accepted;
        }

        if (step.outcome == StepOutcome::Accepted)
        {
            consecutiveRejections = 0;
            currentPose = step.icp.transform;
            lastAcceptedTimestamp = timestamp;
            if (++acceptedScans % std::max<std::size_t>(parameters.insertEvery, 1) == 0)
            {
                step.inserted = voxelMap.insert(scan, currentPose);
            }
            path.push_back({timestamp, currentPose, false});
        }
        else
        {
            ++consecutiveRejections;
        }
        return finish(step);
    }

    /// the pose of the sensor in the frame of the map after the latest accepted scan
    [[nodiscard]] const geometry::types::Transform3D<double>& pose() const noexcept
    {
        return currentPose;
    }

    /// the poses of the accepted scans (and of the first one), in order
    [[nodiscard]] const std::vector<TrajectoryPoint>& trajectory() const noexcept
    {
        return path;
    }

    /// the map
    [[nodiscard]] const geometry::types::VoxelMap& map() const noexcept
    {
        return voxelMap;
    }

    /// how many scans ended with the outcome
    [[nodiscard]] std::size_t count(const StepOutcome outcome) const noexcept
    {
        return counts[static_cast<std::size_t>(outcome)];
    }

    [[nodiscard]] const MapperParams& params() const noexcept
    {
        return parameters;
    }

private:
    static constexpr double Pi = 3.14159265358979323846;

    MapperStep finish(const MapperStep& step)
    {
        ++counts[static_cast<std::size_t>(step.outcome)];
        return step;
    }

    MapperParams parameters;
    geometry::types::VoxelMap voxelMap;
    geometry::types::Transform3D<double> currentPose{};
    std::vector<TrajectoryPoint> path;
    std::array<std::size_t, StepOutcomeCount> counts{};
    bool started{false};
    bool haveFirst{false};
    Timestamp startTimestamp{};
    Timestamp lastAcceptedTimestamp{};
    std::size_t consecutiveRejections{0};
    std::size_t acceptedScans{0};
};

} // namespace lidar_viewer::slam

#endif //LIDAR_VIEWER_LIDARMAPPER_H
