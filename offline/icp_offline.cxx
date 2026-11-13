// Runs the lidar odometry (ICP between consecutive frames, with plausibility checks) over a recording
// and reports how it behaves: how many frames were accepted and why the others were not, how far the
// sensor moved from frame to frame, how well the matched points fit, how long it took. It tells
// whether the lidar alone can follow the movement in a recording.
//
//   lidar_icp_offline recording.bin [options]
//
// The recording is the file written by `lidar_viewer -o recording.bin`; its timestamps are read from
// recording.bin.ts when that exists.

#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/io/IoStream.h"
#include "RecordingStream.h"
#include "lidar_viewer/dev/io/Timestamp.h"
#include "lidar_viewer/dev/io/TimestampFile.h"
#include "lidar_viewer/geometry/functions/DepthImageToMetricPointCloudWithNormals.h"
#include "lidar_viewer/geometry/types/CygLidarD1DepthFrame.h"
#include "lidar_viewer/linalg/Vector.h"
#include "lidar_viewer/slam/LidarOdometry.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

namespace
{

using namespace lidar_viewer;
using slam::StepOutcome;
using offline::RecordingStream;

struct Options
{
    std::string recording;
    size_t maxFrames{0};                 // 0: all
    size_t stride{1};                    // use every n-th frame only
    std::string csv;
    slam::OdometryParams odometry;
};

std::string usage()
{
    const slam::OdometryParams defaults;
    std::ostringstream text;
    text << "Usage: lidar_icp_offline recording.bin [options]\n"
            "  --distance m         matching distance of the first ICP iteration, metres (default "
         << defaults.icp.maxCorrespondenceDistance << ")\n"
            "  --min-distance m     matching distance after shrinking, metres (default " << defaults.icp.minCorrespondenceDistance << ")\n"
            "  --iterations n       ICP iterations per frame (default " << defaults.icp.maxIterations << ")\n"
            "  --min-points n       frames with fewer valid pixels are skipped (default " << defaults.minPoints << ")\n"
            "  --max-residual m     reject a frame whose matched points are further than this, rms, metres (default " << defaults.maxResidual << ")\n"
            "  --min-overlap f      reject a frame of which less than this share found a partner, 0..1 (default " << defaults.minOverlap << ")\n"
            "  --max-speed m/s      reject a motion faster than this (default " << defaults.maxSpeed << ")\n"
            "  --max-turn deg/s     reject a turn faster than this (default " << defaults.maxTurnRate << ")\n"
            "  --point-to-point     register with point-to-point ICP, as before (default: point-to-plane with normals from the depth image)\n"
            "  --warmup s           ignore the first s seconds of the recording: the depth readings settle for about 5 s after the start (default 8)\n"
            "  --max-rejections n   after n rejected frames in a row the latest one becomes the reference, 0 never (default "
         << defaults.maxConsecutiveRejections << ")\n"
            "  --stride n           register only every n-th frame (n times bigger steps)\n"
            "  --max-frames n       stop after n distinct frames\n"
            "  --csv file           write one line per frame to file\n";
    return text.str();
}

std::optional<Options> parse(int argc, char** argv)
{
    Options options;
    options.odometry.warmupSeconds = 8.0;   // see OdometryParams::warmupSeconds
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
        double v = 0.0;
        if (arg == "--distance") { if (!number(v)) { return std::nullopt; } options.odometry.icp.maxCorrespondenceDistance = v; }
        else if (arg == "--min-distance") { if (!number(v)) { return std::nullopt; } options.odometry.icp.minCorrespondenceDistance = v; }
        else if (arg == "--iterations") { if (!number(v)) { return std::nullopt; } options.odometry.icp.maxIterations = static_cast<size_t>(v); }
        else if (arg == "--min-points") { if (!number(v)) { return std::nullopt; } options.odometry.minPoints = static_cast<size_t>(v); }
        else if (arg == "--max-residual") { if (!number(v)) { return std::nullopt; } options.odometry.maxResidual = v; }
        else if (arg == "--min-overlap") { if (!number(v)) { return std::nullopt; } options.odometry.minOverlap = v; }
        else if (arg == "--max-speed") { if (!number(v)) { return std::nullopt; } options.odometry.maxSpeed = v; }
        else if (arg == "--max-turn") { if (!number(v)) { return std::nullopt; } options.odometry.maxTurnRate = v; }
        else if (arg == "--max-rejections") { if (!number(v)) { return std::nullopt; } options.odometry.maxConsecutiveRejections = static_cast<size_t>(v); }
        else if (arg == "--point-to-point") { options.odometry.method = slam::IcpMethod::PointToPoint; }
        else if (arg == "--warmup") { if (!number(v) || v < 0) { return std::nullopt; } options.odometry.warmupSeconds = v; }
        else if (arg == "--stride") { if (!number(v) || v < 1) { return std::nullopt; } options.stride = static_cast<size_t>(v); }
        else if (arg == "--max-frames") { if (!number(v)) { return std::nullopt; } options.maxFrames = static_cast<size_t>(v); }
        else if (arg == "--csv") { const char* path = next(); if (path == nullptr) { return std::nullopt; } options.csv = path; }
        else if (!arg.empty() && arg[0] != '-' && options.recording.empty()) { options.recording = arg; }
        else { return std::nullopt; }
    }
    if (options.recording.empty())
    {
        return std::nullopt;
    }
    return options;
}

const char* name(const geometry::functions::IcpStatus status)
{
    switch (status)
    {
        case geometry::functions::IcpStatus::Converged: return "converged";
        case geometry::functions::IcpStatus::MaxIterations: return "max_iterations";
        case geometry::functions::IcpStatus::TooFewCorrespondences: return "too_few_correspondences";
        case geometry::functions::IcpStatus::Degenerate: return "degenerate";
    }
    return "?";
}

/// what was seen of one frame
struct Row
{
    size_t index;
    slam::OdometryStep step;
    size_t points;
    double stepMm;
    double stepDeg;
    double updateMs;
    double poseMm[3];   // accumulated pose after this frame
    double poseYawDeg;  // rotation of the pose about the vertical (y) axis, from the first frame
    double poseAngleDeg;   // the whole rotation of the pose, from the first frame
    double medianZMm;   // median distance along the view axis of the frame's points
    size_t constrained; // point-to-plane: how many of the 6 directions of motion the points determine
    double eigenRatio[6];   // point-to-plane: the eigenvalues of the system, each divided by the largest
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

void printRow(const std::string& label, const std::vector<double>& values, const std::string& unit)
{
    std::cout << "  " << std::left << std::setw(26) << label << std::right << std::fixed << std::setprecision(2)
              << "median " << std::setw(9) << percentile(values, 0.5)
              << "   90% " << std::setw(9) << percentile(values, 0.9)
              << "   max " << std::setw(9) << percentile(values, 1.0) << "  " << unit << "\n";
}

/// how many values fall below each limit and above the last one, e.g. limits {5, 20}: < 5, 5-20, > 20
void printBuckets(const std::string& label, const std::vector<double>& values, const std::vector<double>& limits,
                  const std::string& unit)
{
    std::vector<size_t> counts(limits.size() + 1, 0);
    for (const double v : values)
    {
        size_t bucket = 0;
        while (bucket < limits.size() && v >= limits[bucket])
        {
            ++bucket;
        }
        ++counts[bucket];
    }
    std::cout << "  " << std::left << std::setw(26) << label << std::right << std::fixed << std::setprecision(1);
    for (size_t i = 0; i < counts.size(); ++i)
    {
        const double share = 100.0 * static_cast<double>(counts[i]) / static_cast<double>(values.size());
        if (i == 0) { std::cout << "< " << limits[0] << ' ' << unit << ": "; }
        else if (i == limits.size()) { std::cout << "   > " << limits[i - 1] << ": "; }
        else { std::cout << "   " << limits[i - 1] << "-" << limits[i] << ": "; }
        std::cout << share << " %";
    }
    std::cout << "\n";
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
        dev::io::IoStream input;
        input.createAndOpen<RecordingStream>(options->recording);
        dev::cyglidar::CygLidarD1 lidar{input};

        std::ifstream timestampFile{options->recording + ".ts", std::ios::binary};
        dev::io::ReplayTimestamps replay{timestampFile.is_open() ? &timestampFile : nullptr};
        lidar.setTimestampSource(std::ref(replay));

        const auto& attributes = geometry::types::CygLidarD1DepthFrame;   // the same as in the viewer
        static_assert(geometry::types::CygLidarD1DepthFrame.frameResolution == dev::cyglidar::CygLidarD1::get3dFrameWindow());
        const auto& p = options->odometry;
        std::cout << "Recording: " << options->recording << "\n"
                  << "Timestamps: " << (replay.hasRecordedTimestamps() ? "recorded (" + options->recording + ".ts)"
                                                                      : std::string{"not recorded, frames assumed 100 ms apart"}) << "\n"
                  << "Depth: " << attributes.depthRange.first << ".." << attributes.depthRange.second << " mm, scale "
                  << attributes.depthScale << ", columns " << attributes.validColumns.first << ".." << attributes.validColumns.second
                  << ", " << attributes.rotationY << " degrees vertical field of view (CygLidarD1DepthFrame)\n"
                  << "ICP: " << (p.method == slam::IcpMethod::PointToPlane ? "point-to-plane (normals from the depth image)" : "point-to-point")
                  << ", matching distance " << p.icp.maxCorrespondenceDistance << " m shrinking to " << p.icp.minCorrespondenceDistance
                  << " m, up to " << p.icp.maxIterations << " iterations, identity as the starting guess\n"
                  << "Accepted when: converged, residual <= " << p.maxResidual << " m, overlap >= " << p.minOverlap
                  << ", speed <= " << p.maxSpeed << " m/s, turn <= " << p.maxTurnRate << " deg/s; at least " << p.minPoints << " points\n"
                  << "Warm-up: the first " << p.warmupSeconds << " s are ignored (the depth readings settle after the start); poses are relative to the first frame after it\n\n";

        slam::LidarOdometry odometry{p};
        std::vector<Row> rows;
        dev::cyglidar::CygLidarD1::DepthImage3D previousDepth{};
        dev::io::Timestamp lastStamp{};
        size_t frames = 0;
        size_t duplicates = 0;
        size_t notReceived = 0;
        std::vector<double> validPixels;

        size_t distinctSeen = 0;
        std::vector<double> medianDistance;   // per frame, mm along the view axis
        for (;;)
        {
            if (options->maxFrames != 0 && frames >= options->maxFrames)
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
                ++notReceived;   // a frame with a wrong header: nothing new was parsed
                continue;
            }
            lastStamp = stamp;
            if (frames > 0 && depth == previousDepth)
            {
                ++duplicates;    // the same frame written twice (older recordings repeat the latest frame)
                continue;
            }
            previousDepth = depth;
            if (options->stride > 1 && (distinctSeen++ % options->stride) != 0)
            {
                continue;
            }

            auto scan = geometry::functions::depthImageToMetricPointCloudWithNormals(depth, attributes);
            const auto& cloud = scan.points;
            double frameMedianMm = 0.0;
            if (!cloud.empty())
            {
                std::vector<double> forward;
                forward.reserve(cloud.size());
                for (const auto& point : cloud) { forward.push_back(point[2] * 1000.0); }
                frameMedianMm = percentile(std::move(forward), 0.5);
                medianDistance.push_back(frameMedianMm);
            }
            validPixels.push_back(static_cast<double>(cloud.size()));
            const auto points = cloud.size();

            const auto started = std::chrono::steady_clock::now();
            const auto step = odometry.update(std::move(scan), stamp);
            const auto finished = std::chrono::steady_clock::now();

            Row row{};
            row.index = frames++;
            row.step = step;
            row.points = points;
            if (step.registered)
            {
                row.stepMm = linalg::norm(step.icp.transform.translation()) * 1000.0;
                row.stepDeg = geometry::functions::detail::rotationAngle(step.icp.transform.rotation()) * 180.0 / M_PI;
            }
            row.updateMs = std::chrono::duration<double, std::milli>(finished - started).count();
            const auto pose = odometry.pose().translation();
            for (size_t axis = 0; axis < 3; ++axis) { row.poseMm[axis] = pose[axis] * 1000.0; }
            const auto rotation = odometry.pose().rotation();
            row.poseYawDeg = std::atan2(rotation(0, 2), rotation(2, 2)) * 180.0 / M_PI;
            row.poseAngleDeg = geometry::functions::detail::rotationAngle(rotation) * 180.0 / M_PI;
            row.medianZMm = frameMedianMm;
            row.constrained = step.registered ? step.icp.constrainedDimensions : 0;
            for (size_t k = 0; k < 6; ++k)
            {
                row.eigenRatio[k] = step.registered && step.icp.eigenvalues[0] > 0.0 ? step.icp.eigenvalues[k] / step.icp.eigenvalues[0] : 0.0;
            }
            rows.push_back(row);
        }

        if (!options->csv.empty())
        {
            std::ofstream csv{options->csv};
            csv << "index,seconds,outcome,icp_status,iterations,points,inliers,rmse_mm,step_mm,step_deg,speed_mm_s,turn_deg_s,reset,update_ms,pose_x_mm,pose_y_mm,pose_z_mm,pose_yaw_deg,pose_angle_deg,median_z_mm,constrained_dims,eig2,eig3,eig4,eig5,eig6\n";
            for (const auto& r : rows)
            {
                csv << r.index << ',' << r.step.seconds << ',' << slam::toString(r.step.outcome) << ','
                    << (r.step.registered ? name(r.step.icp.status) : "-") << ',' << r.step.icp.iterations << ',' << r.points << ','
                    << r.step.icp.inliers << ',' << (r.step.registered && std::isfinite(r.step.icp.rmse) ? r.step.icp.rmse * 1000.0 : -1.0) << ','
                    << r.stepMm << ',' << r.stepDeg << ',' << r.step.speed * 1000.0 << ',' << r.step.turnRate << ','
                    << (r.step.referenceReset ? 1 : 0) << ',' << r.updateMs << ',' << r.poseMm[0] << ',' << r.poseMm[1] << ',' << r.poseMm[2] << ','
                    << r.poseYawDeg << ',' << r.poseAngleDeg << ',' << r.medianZMm << ',' << r.constrained;
                for (size_t k = 1; k < 6; ++k) { csv << ',' << r.eigenRatio[k]; }
                csv << '\n';
            }
        }

        std::cout << "Frames: " << frames << " distinct, " << duplicates << " repeated of the one before (skipped), "
                  << notReceived << " not received\n";
        if (frames < 2)
        {
            std::cout << "Fewer than two distinct frames: nothing to register.\n";
            return EXIT_SUCCESS;
        }

        std::cout << "\nWhat became of the frames:\n";
        for (size_t i = 0; i < slam::StepOutcomeCount; ++i)
        {
            const auto outcome = static_cast<StepOutcome>(i);
            if (odometry.count(outcome) == 0)
            {
                continue;
            }
            std::cout << "  " << std::left << std::setw(20) << slam::toString(outcome) << std::right << std::setw(6) << odometry.count(outcome)
                      << "  (" << std::fixed << std::setprecision(1)
                      << 100.0 * static_cast<double>(odometry.count(outcome)) / static_cast<double>(frames) << " %)\n";
        }
        size_t resets = 0;
        for (const auto& r : rows) { resets += r.step.referenceReset ? 1 : 0; }
        std::cout << "  reference resets: " << resets << "\n";

        // ICP's own verdict on the frames it registered, whatever the checks then said
        size_t statusCounts[4] = {0, 0, 0, 0};
        size_t registered = 0;
        std::vector<double> seconds, updateMs, iterations;
        std::vector<double> stepMm, stepDeg, rmse, overlap, speed, turn;
        for (const auto& r : rows)
        {
            updateMs.push_back(r.updateMs);
            if (!r.step.registered)
            {
                continue;
            }
            ++registered;
            ++statusCounts[static_cast<size_t>(r.step.icp.status)];
            seconds.push_back(r.step.seconds * 1000.0);
            iterations.push_back(static_cast<double>(r.step.icp.iterations));
            if (r.step.outcome == StepOutcome::Accepted)
            {
                stepMm.push_back(r.stepMm);
                stepDeg.push_back(r.stepDeg);
                rmse.push_back(r.step.icp.rmse * 1000.0);
                overlap.push_back(100.0 * static_cast<double>(r.step.icp.inliers) / static_cast<double>(r.points));
                speed.push_back(r.step.speed * 1000.0);
                turn.push_back(r.step.turnRate);
            }
        }
        std::cout << "\nICP on the " << registered << " registered frames:";
        for (const auto status : {geometry::functions::IcpStatus::Converged, geometry::functions::IcpStatus::MaxIterations,
                                  geometry::functions::IcpStatus::TooFewCorrespondences, geometry::functions::IcpStatus::Degenerate})
        {
            std::cout << "  " << name(status) << " " << statusCounts[static_cast<size_t>(status)];
        }
        std::cout << "\n\nAll frames:\n";
        printRow("valid pixels per frame", validPixels, "of 9600");
        printRow("distance of the median pixel", medianDistance, "mm (compare with a tape measure)");
        printRow("time since the reference", seconds, "ms");
        printRow("iterations", iterations, "");
        printRow("time per frame", updateMs, "ms");
        if (stepMm.empty())
        {
            std::cout << "\nNo frame was accepted.\n";
            return EXIT_SUCCESS;
        }
        std::cout << "\nAccepted frames only (" << stepMm.size() << "):\n";
        printRow("sensor motion per step", stepMm, "mm");
        printRow("sensor rotation per step", stepDeg, "deg");
        printRow("speed", speed, "mm/s");
        printRow("turn rate", turn, "deg/s");
        printRow("matched points", overlap, "% of the scan");
        printRow("residual (rmse)", rmse, "mm");
        printBuckets("motion per step", stepMm, {5.0, 20.0, 50.0, 100.0}, "mm");
        printBuckets("rotation per step", stepDeg, {0.5, 2.0, 5.0, 15.0}, "deg");

        const auto pose = odometry.pose();
        double path = 0.0;
        for (const double v : stepMm) { path += v; }
        std::cout << "\nTrajectory: " << odometry.trajectory().size() << " poses; the final pose is "
                  << std::fixed << std::setprecision(0) << pose.translation()[0] * 1000.0 << ", " << pose.translation()[1] * 1000.0 << ", "
                  << pose.translation()[2] * 1000.0 << " mm from the first frame, turned by "
                  << std::setprecision(1) << geometry::functions::detail::rotationAngle(pose.rotation()) * 180.0 / M_PI
                  << " deg; the steps add up to " << std::setprecision(0) << path << " mm.\n"
                  << "Compare the sum with how far you really moved the sensor: noise adds a little, frames which\n"
                     "were not accepted are missing from it. A step far above what a hand can do in the time\n"
                     "between two frames means ICP locked onto a wrong match that the checks did not catch.\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << "\n";
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
