#ifndef LIDAR_VIEWER_OFFLINE_RECORDINGSTREAM_H
#define LIDAR_VIEWER_OFFLINE_RECORDINGSTREAM_H

#include "lidar_viewer/dev/io/IoStreamBase.h"

#include <chrono>
#include <fstream>
#include <stdexcept>
#include <string>

namespace lidar_viewer::offline
{

/// The recording read like a lidar would send it: no delays (unlike dev::io::BinaryFile, which sleeps
/// at every read) and the file is opened for reading only.
class RecordingStream
        : public dev::io::IoStreamBase
{
public:
    explicit RecordingStream(const std::string& fileName)
        : file{fileName, std::ios::binary}
    {
        if (!file.is_open())
        {
            throw std::runtime_error{"Unable to open file : " + fileName};
        }
    }

    void open() override {}

    unsigned int read(void* ptr, unsigned int size, const std::chrono::milliseconds) const override
    {
        file.read(static_cast<char*>(ptr), size);
        if (static_cast<unsigned int>(file.gcount()) != size)
        {
            throw std::runtime_error{"end of the recording"};
        }
        return size;
    }

    void write(const void*, unsigned int, bool) const override {}
    void close() const override {}

private:
    mutable std::ifstream file;
};

} // namespace lidar_viewer::offline

#endif //LIDAR_VIEWER_OFFLINE_RECORDINGSTREAM_H
