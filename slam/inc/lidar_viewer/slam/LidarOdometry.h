#ifndef LIDAR_VIEWER_LIDARODOMETRY_H
#define LIDAR_VIEWER_LIDARODOMETRY_H

#include "lidar_viewer/geometry/functions/Icp.h"
#include "lidar_viewer/geometry/functions/IcpPointToPlane.h"
#include "lidar_viewer/geometry/types/OctreeFromPointCloud.h"
#include "lidar_viewer/geometry/types/PointCloud.h"
#include "lidar_viewer/geometry/types/PointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/Transform3D.h"
#include "lidar_viewer/linalg/Point.h"
#include "lidar_viewer/linalg/Vector.h"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <vector>

namespace lidar_viewer::slam
{

/// Time of a scan, the same type as dev::io::Timestamp (repeated to avoid depending on the device library).
using Timestamp = std::chrono::steady_clock::time_point;

/// A scan: the points in metres, in the frame of the sensor.
using Cloud = geometry::types::PointCloud3D<float>;

/// How a scan is registered with the reference.
enum class IcpMethod : std::uint8_t
{
    PointToPoint,   ///< geometry::functions::icp(): needs only the points
    PointToPlane    ///< geometry::functions::icpPointToPlane(): needs the normals too, handles flat walls much better
};

/// What became of a scan given to LidarOdometry::update().
enum class StepOutcome : std::uint8_t
{
    First,              ///< the first scan: nothing to register with, it becomes the reference
    Accepted,           ///< registered, passed all the checks: the pose was updated
    SkippedSparse,      ///< too few points to register (e.g. most of the image out of range), ignored
    BadTimestamp,       ///< not later than the reference, so no time to move in: ignored
    RejectedIcp,        ///< ICP found too few pairs or a degenerate set (or did not converge, see OdometryParams::acceptIterationLimit)
    RejectedResidual,   ///< registered, but the error of the matched pairs is too large
    RejectedOverlap,    ///< registered, but too small a share of the scan found a partner
    RejectedMotion,     ///< registered, but the motion is faster than the limits allow
    WarmingUp           ///< received within OdometryParams::warmupSeconds of the first scan: ignored
};

/// number of values of StepOutcome
inline constexpr std::size_t StepOutcomeCount = 9;

inline const char* toString(const StepOutcome outcome) noexcept
{
    switch (outcome)
    {
        case StepOutcome::First: return "first";
        case StepOutcome::Accepted: return "accepted";
        case StepOutcome::SkippedSparse: return "skipped_sparse";
        case StepOutcome::BadTimestamp: return "bad_timestamp";
        case StepOutcome::RejectedIcp: return "rejected_icp";
        case StepOutcome::RejectedResidual: return "rejected_residual";
        case StepOutcome::RejectedOverlap: return "rejected_overlap";
        case StepOutcome::RejectedMotion: return "rejected_motion";
        case StepOutcome::WarmingUp: return "warming_up";
    }
    return "?";
}

/// Settings of LidarOdometry; first guesses, to be tuned on recordings.
struct OdometryParams
{
    /// settings of the registration of a scan with the reference; the starting guess is always the identity
    geometry::functions::IcpParams icp{.maxIterations = 30,
                                       .maxCorrespondenceDistance = 0.3,
                                       .shrinkFactor = 0.7,
                                       .minCorrespondenceDistance = 0.02,
                                       .minStep = 1e-5,
                                       .minRmseChange = 1e-6,
                                       .minCorrespondences = 100,
                                       .minSingularValueRatio = 1e-6};
    /// Whether a registration that used up all the iterations is still taken if it passes the checks below.
    bool acceptIterationLimit{true};
    /// Scans within this many seconds of the first one are ignored: the D1 depth takes about 5 s to settle. 0: none.
    double warmupSeconds{0.0};
    /// scans with fewer points are ignored
    std::size_t minPoints{300};
    /// a registration is accepted only if the root mean square error of the matched pairs, in metres, is not larger
    double maxResidual{0.02};
    /// ... and if at least this share of the points of the scan found a partner (0 to 1)
    double minOverlap{0.3};
    /// ... and if the sensor moved no faster than this, in metres per second
    double maxSpeed{1.0};
    /// ... and turned no faster than this, in degrees per second
    double maxTurnRate{180.0};
    /// After this many rejected scans in a row the latest scan becomes the reference, pose unchanged. 0: never.
    std::size_t maxConsecutiveRejections{10};
    /// Registration method; point-to-plane needs normals in the scan and the reference, otherwise point-to-point is used.
    IcpMethod method{IcpMethod::PointToPlane};
};

/// The result of one scan.
struct OdometryStep
{
    StepOutcome outcome{StepOutcome::SkippedSparse};
    /// true when the scan was registered with the reference (ICP ran), whether it was accepted or not
    bool registered{false};
    /// the result of ICP, meaningful only when `registered`; its transform maps the scan into the frame of the reference
    geometry::functions::IcpResult icp{geometry::types::Transform3D<double>{}, std::numeric_limits<double>::infinity(), 0, 0,
                                       geometry::functions::IcpStatus::TooFewCorrespondences};
    /// seconds since the reference scan
    double seconds{0.0};
    /// speed in metres per second and turn rate in degrees per second implied by the registration, when `registered`
    double speed{0.0};
    double turnRate{0.0};
    /// the scan became the new reference although it was rejected (see OdometryParams::maxConsecutiveRejections)
    bool referenceReset{false};
};

/// A pose of the sensor on the trajectory.
struct TrajectoryPoint
{
    Timestamp timestamp;
    /// maps the frame of the sensor to the world, the frame of the first scan
    geometry::types::Transform3D<double> pose;
    /// the reference was reset here: the pose is not connected to the one before it
    bool afterReset{false};
};

/// A consistent copy of the latest state for drawing from another thread; the clouds are shared and never modified.
struct OdometrySnapshot
{
    /// the reference scan the latest scan was registered with (empty before the first scan)
    std::shared_ptr<const Cloud> reference;
    /// the latest scan (empty before the first scan)
    std::shared_ptr<const Cloud> current;
    OdometryStep step;
    /// the pose after the latest scan
    geometry::types::Transform3D<double> pose;
    /// number of scans given to update() so far
    std::size_t scans{0};
};

/// Lidar odometry: registers every scan with a reference scan (ICP) and chains the motions into a trajectory, the pose being
/// in the frame of the first scan. A registration failing the checks (convergence, error, overlap, speed) is dropped.
/// update() is for one thread, the accessors may be called from others.
class LidarOdometry
{
public:
    explicit LidarOdometry(OdometryParams params = {})
        : parameters{params}
    {}

    /// Registers a scan with the reference and updates the pose when the result is believable.
    /// @param scan the points in metres in the frame of the sensor
    /// @param timestamp when the scan was received; it must increase from scan to scan
    /// @return what became of the scan
    OdometryStep update(Cloud scan, const Timestamp timestamp)
    {
        return process(std::make_shared<Scan>(std::move(scan), Cloud{}), timestamp);
    }

    /// The same for a scan with normals, which enables the point-to-plane registration (OdometryParams::method).
    /// @param scan the points in metres in the frame of the sensor and the normal at each point
    /// @param timestamp when the scan was received; it must increase from scan to scan
    /// @return what became of the scan
    OdometryStep update(geometry::types::PointCloudWithNormals scan, const Timestamp timestamp)
    {
        return process(std::make_shared<Scan>(std::move(scan.points), std::move(scan.normals)), timestamp);
    }

    /// the pose of the sensor after the latest accepted scan
    [[nodiscard]] geometry::types::Transform3D<double> pose() const
    {
        std::lock_guard lock{mutex};
        return currentPose;
    }

    /// the poses of the accepted scans (and of the first one and of the resets), in order
    [[nodiscard]] std::vector<TrajectoryPoint> trajectory() const
    {
        std::lock_guard lock{mutex};
        return path;
    }

    /// how many scans ended with the outcome
    [[nodiscard]] std::size_t count(const StepOutcome outcome) const
    {
        std::lock_guard lock{mutex};
        return counts[static_cast<std::size_t>(outcome)];
    }

    /// the latest state, see OdometrySnapshot
    [[nodiscard]] OdometrySnapshot snapshot() const
    {
        std::lock_guard lock{mutex};
        return latest;
    }

    [[nodiscard]] const OdometryParams& params() const noexcept
    {
        return parameters;
    }

private:
    static constexpr double Pi = 3.14159265358979323846;

    /// a scan together with the octree over it (the tree refers to the cloud, so they stay together)
    struct Scan
    {
        Scan(Cloud&& points, Cloud&& pointNormals)
            : cloud{std::move(points)}
            , normals{std::move(pointNormals)}
            , tree{cloud, 32}
        {}

        Scan(const Scan&) = delete;
        Scan& operator = (const Scan&) = delete;

        Cloud cloud;
        Cloud normals;   ///< the normal of each point (a unit vector, zero where unknown), empty when there are none
        geometry::types::OctreeFromPointCloud<linalg::Point3D<float>> tree;
    };

    /// registers the scan with the reference and updates the pose when the result is believable
    OdometryStep process(const std::shared_ptr<Scan>& current, const Timestamp timestamp)
    {
        OdometryStep step;
        const auto reference = this->reference;   // the reference this scan is registered with

        if (!started)
        {
            started = true;
            startTimestamp = timestamp;
        }
        if (parameters.warmupSeconds > 0.0
            && std::chrono::duration<double>(timestamp - startTimestamp).count() < parameters.warmupSeconds)
        {
            step.outcome = StepOutcome::WarmingUp;
            return publish(step, reference, current);
        }
        if (current->cloud.size() < parameters.minPoints)
        {
            step.outcome = StepOutcome::SkippedSparse;
            return publish(step, reference, current);
        }
        if (!reference)
        {
            step.outcome = StepOutcome::First;
            adopt(current, timestamp, false);
            return publish(step, reference, current);
        }
        step.seconds = std::chrono::duration<double>(timestamp - referenceTimestamp).count();
        if (step.seconds <= 0.0)
        {
            step.outcome = StepOutcome::BadTimestamp;
            return publish(step, reference, current);
        }

        step.registered = true;
        const bool usePlanes = parameters.method == IcpMethod::PointToPlane && !current->normals.empty()
                               && !reference->normals.empty();
        step.icp = usePlanes
                   ? geometry::functions::icpPointToPlane(current->cloud, current->normals, reference->tree, reference->normals,
                                                          geometry::types::Transform3D<double>{}, parameters.icp)
                   : geometry::functions::icp(current->cloud, reference->tree, geometry::types::Transform3D<double>{},
                                              parameters.icp);
        step.speed = linalg::norm(step.icp.transform.translation()) / step.seconds;
        step.turnRate = geometry::functions::detail::rotationAngle(step.icp.transform.rotation()) * 180.0 / Pi
                        / step.seconds;

        const double overlap = current->cloud.empty() ? 0.0
                               : static_cast<double>(step.icp.inliers) / static_cast<double>(current->cloud.size());
        const bool icpUsable = step.icp.status == geometry::functions::IcpStatus::Converged
                               || (parameters.acceptIterationLimit
                                   && step.icp.status == geometry::functions::IcpStatus::MaxIterations);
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
            {
                std::lock_guard lock{mutex};
                currentPose = currentPose * step.icp.transform;   // the scan's frame -> the reference's -> the world
            }
            adopt(current, timestamp, false);
        }
        else if (parameters.maxConsecutiveRejections != 0 && ++consecutiveRejections >= parameters.maxConsecutiveRejections)
        {
            step.referenceReset = true;
            adopt(current, timestamp, true);   // the pose stays: the sensor is assumed to be where it was
        }
        return publish(step, reference, current);
    }


    /// makes the scan the reference, at the current pose
    void adopt(const std::shared_ptr<Scan>& scan, const Timestamp timestamp, const bool afterReset)
    {
        reference = scan;
        referenceTimestamp = timestamp;
        consecutiveRejections = 0;
        std::lock_guard lock{mutex};
        path.push_back({timestamp, currentPose, afterReset});
    }

    /// records the step in the counters and the snapshot
    OdometryStep publish(const OdometryStep& step, const std::shared_ptr<Scan>& usedReference,
                         const std::shared_ptr<Scan>& scan)
    {
        std::lock_guard lock{mutex};
        ++counts[static_cast<std::size_t>(step.outcome)];
        latest.reference = usedReference ? std::shared_ptr<const Cloud>{usedReference, &usedReference->cloud} : nullptr;
        latest.current = std::shared_ptr<const Cloud>{scan, &scan->cloud};
        latest.step = step;
        latest.pose = currentPose;
        ++latest.scans;
        return step;
    }

    OdometryParams parameters;

    // used by update() only
    std::shared_ptr<Scan> reference;
    Timestamp referenceTimestamp{};
    bool started{false};
    Timestamp startTimestamp{};
    std::size_t consecutiveRejections{0};

    // shared with the accessors
    mutable std::mutex mutex;
    geometry::types::Transform3D<double> currentPose{};
    std::vector<TrajectoryPoint> path;
    std::array<std::size_t, StepOutcomeCount> counts{};
    OdometrySnapshot latest;
};

} // namespace lidar_viewer::slam

#endif //LIDAR_VIEWER_LIDARODOMETRY_H
