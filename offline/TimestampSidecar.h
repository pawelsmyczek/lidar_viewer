#ifndef LIDAR_VIEWER_OFFLINE_TIMESTAMPSIDECAR_H
#define LIDAR_VIEWER_OFFLINE_TIMESTAMPSIDECAR_H

#include "lidar_viewer/dev/io/BinaryFile.h"
#include "lidar_viewer/dev/io/IoStream.h"
#include "lidar_viewer/dev/io/TimestampFile.h"

#include <chrono>
#include <filesystem>
#include <string>

namespace lidar_viewer::offline
{

/// The timestamp file next to a recording ("<recording>.ts"), opened for reading when it exists; the stream is a pure data
/// file, whose reads ask for no delay (see TimestampReader). replayTimestamps() makes the timestamps of a replay from it.
class TimestampSidecar
{
public:
    explicit TimestampSidecar(const std::string& recording)
    {
        const auto fileName = recording + ".ts";
        if (std::filesystem::exists(fileName))
        {
            file.createAndOpen<dev::io::BinaryFile>(fileName, dev::io::BinaryFile::OpenMode::ReadOnly);
            present = true;
        }
    }

    /// the timestamps of the replayed frames: the recorded ones, or a fixed spacing when there is no file; this object must
    /// outlive the result
    [[nodiscard]] dev::io::ReplayTimestamps replayTimestamps()
    {
        return present ? dev::io::ReplayTimestamps{file} : dev::io::ReplayTimestamps{};
    }

private:
    dev::io::IoStream file;
    bool present{false};
};

} // namespace lidar_viewer::offline

#endif //LIDAR_VIEWER_OFFLINE_TIMESTAMPSIDECAR_H
