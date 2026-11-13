// Builds a map of surfaces from a recording: every frame is registered with the map made of the frames before
// it (point-to-plane ICP against a voxel map, see slam::LidarMapper), which gives the path of the sensor and
// the map at the same time. It writes the map as a point cloud (PLY, one point and normal per voxel, coloured
// by height) and the path as a table, and reports how well it went: how many frames were accepted and why the
// others were not, how well the matched points fit, how long it took and, for a recording which ends where it
// started, how far from the start the path ends.
//
//   lidar_map_offline recording.bin [options]
//
// The recording is the file written by `lidar_viewer -o recording.bin`; its timestamps are read from
// recording.bin.ts when that exists. The frame of the map is the frame of the first scan after the warm-up:
// x to the right, y up and z forward, in metres; a positive yaw is a turn to the right (about the y axis).

#include "RecordingStream.h"

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/Timestamp.h"
#include "lidar_viewer/dev/io/TimestampFile.h"
#include "lidar_viewer/geometry/functions/DepthImageToMetricPointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/CygLidarD1DepthFrame.h"
#include "lidar_viewer/slam/LidarMapper.h"
#include "lidar_viewer/slam/LoopClosure.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

using namespace lidar_viewer;
using offline::RecordingStream;
using slam::StepOutcome;

constexpr double Pi = 3.14159265358979323846;

struct Options
{
    std::string recording;
    std::string ply;            // empty: next to the recording
    std::string trajectory;     // empty: next to the recording
    bool writePly{true};
    size_t maxFrames{0};        // 0: all
    size_t stride{1};           // use every n-th frame only
    slam::MapperParams mapper;
    bool closeLoops{false};
    size_t keyframeEvery{8};    // every n-th accepted frame is a keyframe for the search for loops
    slam::LoopClosureParams loop;
    // overrides of the lens model and the depth scale of geometry::types::CygLidarD1DepthFrame (for calibration)
    std::optional<double> fovY;
    std::optional<double> depthScale;
    std::optional<double> focalScaleX;
    std::optional<double> principalX;
    std::optional<double> principalY;
};

std::string usage()
{
    const slam::MapperParams d;
    std::ostringstream text;
    text << "Usage: lidar_map_offline recording.bin [options]\n"
            "  --ply file           the map as a point cloud (default recording.bin.map.ply)\n"
            "  --no-ply             do not write the map\n"
            "  --trajectory file    one line per frame: outcome, error, pose (default recording.bin.trajectory.csv)\n"
            "  --voxel m            edge of a voxel of the map, metres (default " << d.map.voxelSize << ")\n"
            "  --min-count n        observations a voxel needs to count (default " << d.map.minCount << ")\n"
            "  --planar             the sensor moves only in the horizontal plane (a tripod, a turntable): no pitch, roll or vertical motion\n"
            "  --constrained-ratio r  a direction of motion whose eigenvalue is below this share of the largest is not moved (default " << d.icp.constrainedRatio << ")\n"
            "  --min-normal-dot d   a pair is used when the dot product of the two normals is at least this (default " << d.icp.minNormalDot << ")\n"
            "  --warmup s           ignore the first s seconds: the depth readings settle after the start (default 10)\n"
            "  --distance m         matching distance of the first ICP iteration, metres (default " << d.icp.maxCorrespondenceDistance << ")\n"
            "  --iterations n       ICP iterations per frame (default " << d.icp.maxIterations << ")\n"
            "  --subsample n        register with every n-th point (default " << d.subsample << ")\n"
            "  --max-residual m     reject a frame whose matched points are further than this from the planes, rms (default " << d.maxResidual << ")\n"
            "  --min-overlap f      reject a frame of which less than this share found a partner, 0..1 (default " << d.minOverlap << ")\n"
            "  --max-speed m/s      reject a motion faster than this (default " << d.maxSpeed << ")\n"
            "  --max-turn deg/s     reject a turn faster than this (default " << d.maxTurnRate << ")\n"
            "  --insert-every n     add only every n-th accepted frame to the map (default " << d.insertEvery << ")\n"
            "  --close-loops        find where the path comes back to a place seen before and correct the path and the map with it\n"
            "  --keyframe-every n   a keyframe for the search for loops every n accepted frames (default 8)\n"
            "  --loop-distance m    keyframes are candidates for a loop when their poses are closer than this (default " << slam::LoopClosureParams{}.maxDistance << ")\n"
            "  --loop-separation n  ... and at least n keyframes apart in the path (default " << slam::LoopClosureParams{}.minSeparation << ")\n"
            "  --loop-overlap f     a loop needs at least this share of the points to find a partner (default " << slam::LoopClosureParams{}.minOverlap << ")\n"
            "  --loop-sigma m       the standard deviation of the translation of a loop, metres: the smaller, the more it counts (default " << slam::LoopClosureParams{}.loopTranslationSigma << ")\n"
            "  --fov-y deg          override the vertical field of view of the lens model (calibration)\n"
            "  --focal-scale-x f    override the horizontal focal length divided by the vertical one (calibration)\n"
            "  --depth-scale f      override the factor the measured depth is multiplied by (calibration)\n"
            "  --principal-x px     override the principal point column, pixels from the left edge (calibration)\n"
            "  --principal-y px     override the principal point row, pixels from the top edge (calibration)\n"
            "  --stride n           use only every n-th frame (n times bigger steps)\n"
            "  --max-frames n       stop after n distinct frames\n";
    return text.str();
}

std::optional<Options> parse(int argc, char** argv)
{
    Options options;
    options.mapper.warmupSeconds = 10.0;   // see MapperParams::warmupSeconds
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        const auto number = [&](double& target) -> bool
        {
            const char* v = next();
            if (v == nullptr) { return false; }
            target = std::atof(v);
            return true;
        };
        const auto text = [&](std::string& target) -> bool
        {
            const char* v = next();
            if (v == nullptr) { return false; }
            target = v;
            return true;
        };
        double v = 0.0;
        auto& m = options.mapper;
        if (arg == "--ply") { if (!text(options.ply)) { return std::nullopt; } }
        else if (arg == "--no-ply") { options.writePly = false; }
        else if (arg == "--trajectory") { if (!text(options.trajectory)) { return std::nullopt; } }
        else if (arg == "--voxel") { if (!number(v) || v <= 0) { return std::nullopt; } m.map.voxelSize = v; }
        else if (arg == "--min-count") { if (!number(v)) { return std::nullopt; } m.map.minCount = static_cast<std::uint32_t>(v); }
        else if (arg == "--planar") { m.icp.planarMotion = true; }
        else if (arg == "--constrained-ratio") { if (!number(v)) { return std::nullopt; } m.icp.constrainedRatio = v; }
        else if (arg == "--min-normal-dot") { if (!number(v)) { return std::nullopt; } m.icp.minNormalDot = v; }
        else if (arg == "--warmup") { if (!number(v) || v < 0) { return std::nullopt; } m.warmupSeconds = v; }
        else if (arg == "--distance") { if (!number(v)) { return std::nullopt; } m.icp.maxCorrespondenceDistance = v; }
        else if (arg == "--iterations") { if (!number(v)) { return std::nullopt; } m.icp.maxIterations = static_cast<size_t>(v); }
        else if (arg == "--subsample") { if (!number(v) || v < 1) { return std::nullopt; } m.subsample = static_cast<size_t>(v); }
        else if (arg == "--max-residual") { if (!number(v)) { return std::nullopt; } m.maxResidual = v; }
        else if (arg == "--min-overlap") { if (!number(v)) { return std::nullopt; } m.minOverlap = v; }
        else if (arg == "--max-speed") { if (!number(v)) { return std::nullopt; } m.maxSpeed = v; }
        else if (arg == "--max-turn") { if (!number(v)) { return std::nullopt; } m.maxTurnRate = v; }
        else if (arg == "--insert-every") { if (!number(v) || v < 1) { return std::nullopt; } m.insertEvery = static_cast<size_t>(v); }
        else if (arg == "--close-loops") { options.closeLoops = true; }
        else if (arg == "--keyframe-every") { if (!number(v) || v < 1) { return std::nullopt; } options.keyframeEvery = static_cast<size_t>(v); }
        else if (arg == "--loop-distance") { if (!number(v)) { return std::nullopt; } options.loop.maxDistance = v; }
        else if (arg == "--loop-separation") { if (!number(v)) { return std::nullopt; } options.loop.minSeparation = static_cast<size_t>(v); }
        else if (arg == "--loop-overlap") { if (!number(v)) { return std::nullopt; } options.loop.minOverlap = v; }
        else if (arg == "--loop-sigma") { if (!number(v) || v <= 0) { return std::nullopt; } options.loop.loopTranslationSigma = v; }
        else if (arg == "--fov-y") { if (!number(v) || v <= 0) { return std::nullopt; } options.fovY = v; }
        else if (arg == "--focal-scale-x") { if (!number(v) || v <= 0) { return std::nullopt; } options.focalScaleX = v; }
        else if (arg == "--depth-scale") { if (!number(v) || v <= 0) { return std::nullopt; } options.depthScale = v; }
        else if (arg == "--principal-x") { if (!number(v)) { return std::nullopt; } options.principalX = v; }
        else if (arg == "--principal-y") { if (!number(v)) { return std::nullopt; } options.principalY = v; }
        else if (arg == "--stride") { if (!number(v) || v < 1) { return std::nullopt; } options.stride = static_cast<size_t>(v); }
        else if (arg == "--max-frames") { if (!number(v)) { return std::nullopt; } options.maxFrames = static_cast<size_t>(v); }
        else if (!arg.empty() && arg[0] != '-' && options.recording.empty()) { options.recording = arg; }
        else { return std::nullopt; }
    }
    if (options.recording.empty())
    {
        return std::nullopt;
    }
    if (options.ply.empty()) { options.ply = options.recording + ".map.ply"; }
    if (options.trajectory.empty()) { options.trajectory = options.recording + ".trajectory.csv"; }
    return options;
}

/// yaw of a pose, in degrees: the rotation about the vertical (y) axis, positive to the right
double yawOf(const geometry::types::Transform3D<double>& pose)
{
    const auto& r = pose.rotation();   // r(column, row)
    return std::atan2(r(2, 0), r(2, 2)) * 180.0 / Pi;
}

/// pitch of a pose, in degrees: the rotation about the x axis (the sensor nodding), with the yaw taken out first
double pitchOf(const geometry::types::Transform3D<double>& pose)
{
    const auto& r = pose.rotation();   // r(column, row); the order of rotations is yaw (y), then pitch (x), then roll (z)
    return std::asin(std::clamp(-r(2, 1), -1.0, 1.0)) * 180.0 / Pi;
}

/// roll of a pose, in degrees: the rotation about the forward (z) axis (the sensor tilting sideways)
double rollOf(const geometry::types::Transform3D<double>& pose)
{
    const auto& r = pose.rotation();
    return std::atan2(r(0, 1), r(1, 1)) * 180.0 / Pi;
}

double angleOf(const geometry::types::Transform3D<double>& pose)
{
    return geometry::functions::detail::rotationAngle(pose.rotation()) * 180.0 / Pi;
}

struct Row
{
    size_t index;
    double seconds;     // since the first frame of the recording
    slam::MapperStep step;
    double poseMm[3];
    double yawDeg;
    double pitchDeg;
    double rollDeg;
    double updateMs;
};

double percentile(std::vector<double> values, const double fraction)
{
    if (values.empty())
    {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    return values[static_cast<size_t>(fraction * static_cast<double>(values.size() - 1) + 0.5)];
}

/// A colour for the height: blue at the bottom, through green, to red at the top.
std::array<std::uint8_t, 3> colourOf(const double fraction)
{
    const double t = std::clamp(fraction, 0.0, 1.0);
    const auto channel = [](const double x) { return static_cast<std::uint8_t>(255.0 * std::clamp(x, 0.0, 1.0)); };
    return {channel(2.0 * t - 1.0), channel(1.0 - std::abs(2.0 * t - 1.0)), channel(1.0 - 2.0 * t)};
}

/// Writes the reliable voxels of the map as a binary PLY: position and normal (float), colour by height.
/// @return the number of points
size_t writePly(const geometry::types::VoxelMap& map, const std::string& fileName)
{
    const auto cloud = map.toPointCloud();
    double lowest = std::numeric_limits<double>::max();
    double highest = std::numeric_limits<double>::lowest();
    for (const auto& p : cloud.points) { lowest = std::min<double>(lowest, p[1]); highest = std::max<double>(highest, p[1]); }

    std::ofstream file{fileName, std::ios::binary | std::ios::trunc};
    if (!file.is_open())
    {
        throw std::runtime_error{"Unable to open file : " + fileName};
    }
    file << "ply\nformat binary_little_endian 1.0\n"
         << "comment lidar_map_offline: x right, y up, z forward, metres; colour by height (y)\n"
         << "element vertex " << cloud.points.size() << "\n"
         << "property float x\nproperty float y\nproperty float z\n"
         << "property float nx\nproperty float ny\nproperty float nz\n"
         << "property uchar red\nproperty uchar green\nproperty uchar blue\n"
         << "end_header\n";
    for (size_t i = 0; i < cloud.points.size(); ++i)
    {
        const std::array<float, 6> values{cloud.points[i][0], cloud.points[i][1], cloud.points[i][2],
                                          cloud.normals[i][0], cloud.normals[i][1], cloud.normals[i][2]};
        file.write(reinterpret_cast<const char*>(values.data()), sizeof(float) * values.size());
        const auto colour = colourOf(highest > lowest ? (cloud.points[i][1] - lowest) / (highest - lowest) : 0.5);
        file.write(reinterpret_cast<const char*>(colour.data()), 3);
    }
    return cloud.points.size();
}

/// what readFrames() counted
struct ReadCounts
{
    size_t frames{0};          // the distinct frames passed on
    size_t duplicates{0};      // frames which repeat the one before (older recordings write the latest frame again)
    size_t notReceived{0};     // frames with a wrong header, nothing new was parsed
};

/// Reads the recording from its start and calls `visit(index, timestamp, depth)` for every distinct frame (after the
/// stride and up to the maximum number of frames). The same frames get the same indices every time it is called.
ReadCounts readFrames(const Options& options,
                      const std::function<void(size_t, dev::io::Timestamp, const dev::cyglidar::CygLidarD1::DepthImage3D&)>& visit)
{
    dev::io::IoStream input;
    input.createAndOpen<RecordingStream>(options.recording);
    dev::cyglidar::CygLidarD1 lidar{input};
    std::ifstream timestampFile{options.recording + ".ts", std::ios::binary};
    dev::io::ReplayTimestamps replay{timestampFile.is_open() ? &timestampFile : nullptr};
    lidar.setTimestampSource(std::ref(replay));

    ReadCounts counts;
    dev::cyglidar::CygLidarD1::DepthImage3D previousDepth{};
    dev::io::Timestamp lastStamp{};
    size_t distinctSeen = 0;
    for (;;)
    {
        if (options.maxFrames != 0 && counts.frames >= options.maxFrames)
        {
            break;
        }
        try
        {
            lidar.readAndParse3dFrame();
        }
        catch (const std::exception&)
        {
            break;   // the end of the recording
        }
        dev::cyglidar::CygLidarD1::DepthImage3D depth{};
        dev::io::Timestamp stamp{};
        lidar.use3dDepthImageWithTimestamp([&](const auto& cloud, dev::io::Timestamp t) { depth = cloud; stamp = t; });
        if (stamp == lastStamp)
        {
            ++counts.notReceived;
            continue;
        }
        lastStamp = stamp;
        if (counts.frames > 0 && depth == previousDepth)
        {
            ++counts.duplicates;
            continue;
        }
        previousDepth = depth;
        if (options.stride > 1 && (distinctSeen++ % options.stride) != 0)
        {
            continue;
        }
        visit(counts.frames++, stamp, depth);
    }
    return counts;
}

/// The corrected pose of every accepted frame: the keyframes are every `keyframeEvery`-th accepted frame, the correction
/// of each is the corrected pose times the inverse of the estimated one, and a frame between two keyframes gets the two
/// corrections blended.
/// @param poses the estimated poses of the accepted frames, in order
/// @param keyframePoses the corrected poses of the keyframes, in order
std::vector<geometry::types::Transform3D<double>> correctedPoses(const std::vector<geometry::types::Transform3D<double>>& poses,
                                                                const std::vector<geometry::types::Transform3D<double>>& estimatedKeyframes,
                                                                const std::vector<geometry::types::Transform3D<double>>& keyframePoses,
                                                                const size_t keyframeEvery)
{
    std::vector<geometry::types::Transform3D<double>> corrections;
    for (size_t k = 0; k < keyframePoses.size(); ++k) { corrections.push_back(keyframePoses[k] * estimatedKeyframes[k].inverse()); }
    std::vector<geometry::types::Transform3D<double>> result;
    result.reserve(poses.size());
    for (size_t m = 0; m < poses.size(); ++m)
    {
        const size_t before = std::min(m / keyframeEvery, corrections.size() - 1);
        const size_t after = std::min(before + 1, corrections.size() - 1);
        const double fraction = before == after ? 0.0 : static_cast<double>(m - before * keyframeEvery) / static_cast<double>(keyframeEvery);
        result.push_back(slam::blendCorrections(corrections[before], corrections[after], fraction) * poses[m]);
    }
    return result;
}

} // namespace

int main(int argc, char** argv)
{
    const auto options = parse(argc, argv);
    if (!options)
    {
        std::cerr << usage();
        return EXIT_FAILURE;
    }

    try
    {
        const bool recordedTimestamps = std::ifstream{options->recording + ".ts", std::ios::binary}.is_open();
        const auto& defaults = geometry::types::CygLidarD1DepthFrame;   // the same as in the viewer, unless overridden
        const geometry::types::DepthFrameAttributes attributes{
                defaults.frameResolution, defaults.depthRange, defaults.rotationX,
                static_cast<float>(options->fovY.value_or(defaults.rotationY)),
                static_cast<float>(options->principalX.value_or(defaults.principalX)),
                static_cast<float>(options->principalY.value_or(defaults.principalY)),
                static_cast<float>(options->depthScale.value_or(defaults.depthScale)),
                defaults.validColumns,
                static_cast<float>(options->focalScaleX.value_or(defaults.horizontalFocalScale))};
        static_assert(geometry::types::CygLidarD1DepthFrame.frameResolution == dev::cyglidar::CygLidarD1::get3dFrameWindow());
        const auto& m = options->mapper;
        std::cout << "Recording: " << options->recording << "\n"
                  << "Timestamps: " << (recordedTimestamps ? "recorded (" + options->recording + ".ts)"
                                                            : std::string{"not recorded, frames assumed 100 ms apart"}) << "\n"
                  << "Lens: vertical fov " << attributes.rotationY << " deg, horizontal focal length x"
                  << attributes.horizontalFocalScale << " (" << attributes.horizontalFieldOfView() << " deg over the valid columns), principal point " << attributes.principalX << ", "
                  << attributes.principalY << " px\n"
                  << "Depth: " << attributes.depthRange.first << ".." << attributes.depthRange.second << " mm, scale "
                  << attributes.depthScale << ", columns " << attributes.validColumns.first << ".." << attributes.validColumns.second << "\n"
                  << "Map: voxels of " << m.map.voxelSize * 100.0 << " cm, a voxel counts after " << m.map.minCount << " observations\n"
                  << "ICP: point-to-plane against the map, matching distance " << m.icp.maxCorrespondenceDistance << " m shrinking to "
                  << std::max(m.icp.minCorrespondenceDistance, 1.5 * m.map.voxelSize) << " m, up to " << m.icp.maxIterations
                  << " iterations, every " << m.subsample << ". point, the previous pose as the starting guess"
                  << (m.icp.planarMotion ? "; planar motion only (x, z, yaw)" : "") << "\n"
                  << "Accepted when: converged, residual <= " << m.maxResidual << " m, overlap >= " << m.minOverlap
                  << ", speed <= " << m.maxSpeed << " m/s, turn <= " << m.maxTurnRate << " deg/s; at least " << m.minPoints << " points\n"
                  << "Warm-up: the first " << m.warmupSeconds << " s are ignored; the map is in the frame of the first frame after it\n"
                  << (options->closeLoops ? "Loop closure: on, a keyframe every " + std::to_string(options->keyframeEvery) + " accepted frames\n" : std::string{})
                  << "\n";

        slam::LidarMapper mapper{m};
        std::vector<Row> rows;
        dev::io::Timestamp firstStamp{};
        double totalTurnDeg = 0.0;   // the signed yaw steps added up
        double previousYaw = 0.0;
        double pathMm = 0.0;
        std::array<double, 3> previousPose{};
        // for the loop closure: the accepted frames and the keyframes among them
        std::vector<size_t> acceptedFrames;
        std::vector<geometry::types::Transform3D<double>> acceptedPoses;
        std::vector<slam::Keyframe> keyframes;

        const auto counts = readFrames(*options, [&](const size_t index, const dev::io::Timestamp stamp, const dev::cyglidar::CygLidarD1::DepthImage3D& depth)
        {
            if (index == 0)
            {
                firstStamp = stamp;
            }
            const auto scan = geometry::functions::depthImageToMetricPointCloudWithNormals(depth, attributes);
            const auto started = std::chrono::steady_clock::now();
            const auto step = mapper.update(scan, stamp);
            const auto finished = std::chrono::steady_clock::now();

            Row row{};
            row.index = index;
            row.seconds = std::chrono::duration<double>(stamp - firstStamp).count();
            row.step = step;
            row.updateMs = std::chrono::duration<double, std::milli>(finished - started).count();
            const auto& pose = mapper.pose();
            for (size_t axis = 0; axis < 3; ++axis) { row.poseMm[axis] = pose.translation()[axis] * 1000.0; }
            row.yawDeg = yawOf(pose);
            row.pitchDeg = pitchOf(pose);
            row.rollDeg = rollOf(pose);
            if (step.outcome == StepOutcome::Accepted)
            {
                pathMm += std::hypot(std::hypot(row.poseMm[0] - previousPose[0], row.poseMm[1] - previousPose[1]), row.poseMm[2] - previousPose[2]);
                double turn = row.yawDeg - previousYaw;
                turn -= 360.0 * std::round(turn / 360.0);   // across the +-180 degrees
                totalTurnDeg += turn;
            }
            if (step.outcome == StepOutcome::Accepted || step.outcome == StepOutcome::First)
            {
                previousPose = {row.poseMm[0], row.poseMm[1], row.poseMm[2]};
                previousYaw = row.yawDeg;
                if (options->closeLoops)
                {
                    if (acceptedFrames.size() % options->keyframeEvery == 0)
                    {
                        slam::Keyframe keyframe;
                        keyframe.frame = index;
                        keyframe.pose = pose;
                        for (size_t i = 0; i < scan.points.size(); i += 2)   // every other point, with a normal
                        {
                            const auto& n = scan.normals[i];
                            if (n[0] != 0.f || n[1] != 0.f || n[2] != 0.f)
                            {
                                keyframe.scan.points.push_back(scan.points[i]);
                                keyframe.scan.normals.push_back(n);
                            }
                        }
                        keyframes.push_back(std::move(keyframe));
                    }
                    acceptedFrames.push_back(index);
                    acceptedPoses.push_back(pose);
                }
            }
            rows.push_back(row);
        });
        const size_t frames = counts.frames;
        const size_t duplicates = counts.duplicates;
        const size_t notReceived = counts.notReceived;

        // the loop closure: the loops, the corrected poses of the keyframes and of all the accepted frames, and the map made again
        std::unordered_map<size_t, geometry::types::Transform3D<double>> correctedByFrame;
        std::optional<geometry::types::VoxelMap> correctedMap;
        std::ostringstream loopReport;
        std::optional<geometry::types::Transform3D<double>> correctedEnd;
        if (options->closeLoops && keyframes.size() > 1)
        {
            auto loopParams = options->loop;
            loopParams.icp.planarMotion = m.icp.planarMotion;   // the loops are registered the way the path was
            loopParams.voxelSize = m.map.voxelSize;
            const auto loopStarted = std::chrono::steady_clock::now();
            const auto loops = slam::findLoopClosures(keyframes, loopParams);
            const auto closed = slam::closeLoops(keyframes, loops, loopParams);
            std::vector<geometry::types::Transform3D<double>> estimatedKeyframes;
            for (const auto& keyframe : keyframes) { estimatedKeyframes.push_back(keyframe.pose); }
            const auto corrected = correctedPoses(acceptedPoses, estimatedKeyframes, closed.poses, options->keyframeEvery);
            for (size_t i = 0; i < acceptedFrames.size(); ++i) { correctedByFrame[acceptedFrames[i]] = corrected[i]; }
            correctedEnd = corrected.back();

            correctedMap.emplace(m.map);
            readFrames(*options, [&](const size_t index, const dev::io::Timestamp, const dev::cyglidar::CygLidarD1::DepthImage3D& depth)
            {
                const auto found = correctedByFrame.find(index);
                if (found != correctedByFrame.end())
                {
                    correctedMap->insert(geometry::functions::depthImageToMetricPointCloudWithNormals(depth, attributes), found->second);
                }
            });
            const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - loopStarted).count();
            loopReport << std::fixed << std::setprecision(1)
                       << "Loop closure: " << keyframes.size() << " keyframes, " << loops.size() << " loops found";
            for (size_t i = 0; i < loops.size() && i < 6; ++i)
            {
                loopReport << (i == 0 ? "\n" : "") << "  keyframe " << loops[i].from << " <- " << loops[i].to << ": residual " << loops[i].rmse * 1000.0
                           << " mm, overlap " << loops[i].overlap * 100.0 << " %, corrected the estimate by " << loops[i].correction * 1000.0 << " mm and "
                           << loops[i].correctionAngle * 180.0 / Pi << " deg\n";
            }
            if (loops.size() > 6) { loopReport << "  ... and " << loops.size() - 6 << " more\n"; }
            loopReport << "  pose graph: cost " << std::setprecision(1) << closed.graph.initialCost << " -> " << closed.graph.finalCost << " in "
                       << closed.graph.iterations << " iterations; " << std::setprecision(1) << seconds << " s with the map made again\n";
        }
        else if (options->closeLoops)
        {
            loopReport << "Loop closure: too few keyframes\n";
        }

        {
            std::ofstream csv{options->trajectory};
            if (!csv.is_open())
            {
                throw std::runtime_error{"Unable to open file : " + options->trajectory};
            }
            csv << "index,seconds,outcome,icp_status,iterations,used,inliers,rmse_mm,constrained_dims,speed_mm_s,turn_deg_s,widened,inserted,update_ms,"
                   "pose_x_mm,pose_y_mm,pose_z_mm,pose_yaw_deg,pose_pitch_deg,pose_roll_deg,eig2,eig3,eig4,eig5,eig6,"
                   "corrected_x_mm,corrected_y_mm,corrected_z_mm,corrected_yaw_deg\n";
            for (const auto& r : rows)
            {
                csv << r.index << ',' << r.seconds << ',' << slam::toString(r.step.outcome) << ',' << static_cast<int>(r.step.icp.status) << ','
                    << r.step.icp.iterations << ',' << r.step.used << ',' << r.step.icp.inliers << ','
                    << (r.step.registered && std::isfinite(r.step.icp.rmse) ? r.step.icp.rmse * 1000.0 : -1.0) << ','
                    << (r.step.registered ? r.step.icp.constrainedDimensions : 0) << ',' << r.step.speed * 1000.0 << ',' << r.step.turnRate << ','
                    << (r.step.widened ? 1 : 0) << ',' << r.step.inserted << ',' << r.updateMs << ','
                    << r.poseMm[0] << ',' << r.poseMm[1] << ',' << r.poseMm[2] << ',' << r.yawDeg << ',' << r.pitchDeg << ',' << r.rollDeg;
                for (size_t k = 1; k < 6; ++k)   // the eigenvalues of the 6x6 system, each as a share of the largest
                {
                    csv << ',' << (r.step.registered && r.step.icp.eigenvalues[0] > 0.0 ? r.step.icp.eigenvalues[k] / r.step.icp.eigenvalues[0] : 0.0);
                }
 				const auto corrected = correctedByFrame.find(r.index);
                if (corrected != correctedByFrame.end())
                {
                    const auto& t = corrected->second.translation();
                    csv << ',' << t[0] * 1000.0 << ',' << t[1] * 1000.0 << ',' << t[2] * 1000.0 << ',' << yawOf(corrected->second);
                }
                else
                {
                    csv << ",,,,";
                }
                csv << '\n';
            }
        }

        std::cout << "Frames: " << frames << " distinct, " << duplicates << " repeated of the one before (skipped), "
                  << notReceived << " not received\n";
        if (frames < 2)
        {
            std::cout << "Fewer than two distinct frames: nothing to map.\n";
            return EXIT_SUCCESS;
        }

        std::cout << "\nWhat became of the frames:\n";
        for (size_t i = 0; i < slam::StepOutcomeCount; ++i)
        {
            const auto outcome = static_cast<StepOutcome>(i);
            if (mapper.count(outcome) == 0)
            {
                continue;
            }
            std::cout << "  " << std::left << std::setw(20) << slam::toString(outcome) << std::right << std::setw(6) << mapper.count(outcome)
                      << "  (" << std::fixed << std::setprecision(1)
                      << 100.0 * static_cast<double>(mapper.count(outcome)) / static_cast<double>(frames) << " %)\n";
        }
        size_t widened = 0;
        for (const auto& r : rows) { widened += r.step.widened ? 1u : 0u; }
        std::cout << "  frames registered with the widened matching distance: " << widened << "\n";

        std::vector<double> rmse, overlap, stepMs, constrained;
        for (const auto& r : rows)
        {
            if (r.step.outcome == StepOutcome::Accepted)
            {
                rmse.push_back(r.step.icp.rmse * 1000.0);
                overlap.push_back(100.0 * static_cast<double>(r.step.icp.inliers) / static_cast<double>(std::max<size_t>(r.step.used, 1)));
                constrained.push_back(static_cast<double>(r.step.icp.constrainedDimensions));
            }
            if (r.step.registered) { stepMs.push_back(r.updateMs); }
        }
        std::cout << std::fixed << std::setprecision(2)
                  << "\nAccepted frames (" << rmse.size() << "):\n"
                  << "  residual to the planes   median " << std::setw(7) << percentile(rmse, 0.5) << "   90% " << std::setw(7) << percentile(rmse, 0.9)
                  << "   max " << std::setw(7) << percentile(rmse, 1.0) << "  mm\n"
                  << "  points with a partner    median " << std::setw(7) << percentile(overlap, 0.5) << "   10% " << std::setw(7) << percentile(overlap, 0.1)
                  << "   min " << std::setw(7) << percentile(overlap, 0.0) << "  %\n"
                  << "  directions determined    median " << std::setw(7) << percentile(constrained, 0.5) << "   min " << std::setw(7) << percentile(constrained, 0.0) << "\n"
                  << "  time per registered frame median " << std::setw(6) << percentile(stepMs, 0.5) << "   90% " << std::setw(7) << percentile(stepMs, 0.9)
                  << "   max " << std::setw(7) << percentile(stepMs, 1.0) << "  ms\n";

        const auto& finalPose = mapper.pose();
        const geometry::types::VoxelMap& finalMap = correctedMap ? *correctedMap : mapper.map();
        const auto cloudSize = options->writePly ? writePly(finalMap, options->ply) : finalMap.toPointCloud().points.size();
        std::cout << "\nMap" << (correctedMap ? " (made again with the corrected poses)" : "") << ": " << finalMap.size() << " voxels, " << cloudSize
                  << " of them reliable" << (options->writePly ? " (written to " + options->ply + ")" : std::string{}) << "\n"
                  << "Trajectory: " << mapper.trajectory().size() << " poses (written to " << options->trajectory << ")\n"
                  << "  path length " << std::setprecision(0) << pathMm << " mm, turned " << std::setprecision(1) << totalTurnDeg << " deg in total (signed yaw steps)\n"
                  << "  the final pose is " << std::setprecision(0) << finalPose.translation()[0] * 1000.0 << ", " << finalPose.translation()[1] * 1000.0 << ", "
                  << finalPose.translation()[2] * 1000.0 << " mm from the start, turned by " << std::setprecision(1) << angleOf(finalPose) << " deg (yaw "
                  << yawOf(finalPose) << ")\n"
                  << "  For a recording which ends where it started, those are the errors of the loop: "
                  << std::setprecision(0) << linalg::norm(finalPose.translation()) * 1000.0 << " mm and " << std::setprecision(1) << angleOf(finalPose) << " deg.\n";
        if (options->closeLoops)
        {
            std::cout << "\n" << loopReport.str();
            if (correctedEnd)
            {
                std::cout << "  after the correction the path ends " << std::setprecision(0) << linalg::norm(correctedEnd->translation()) * 1000.0 << " mm and "
                          << std::setprecision(1) << angleOf(*correctedEnd) << " deg from the start (it ended " << std::setprecision(0)
                          << linalg::norm(finalPose.translation()) * 1000.0 << " mm and " << std::setprecision(1) << angleOf(finalPose) << " deg from it)\n";
            }
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
