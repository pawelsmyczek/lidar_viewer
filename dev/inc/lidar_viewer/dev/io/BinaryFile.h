#ifndef LIDAR_VIEWER_BINARYFILE_H
#define LIDAR_VIEWER_BINARYFILE_H

#include "lidar_viewer/dev/io/IoStream.h"
#include <fstream>

namespace lidar_viewer::dev::io
{

class BinaryFile
        : public IoStreamBase
{
public:
    /// What happens when the file is opened.
    enum class OpenMode
    {
        Existing,        ///< the file must exist, its content is kept (the failure to open it throws)
        CreateIfMissing, ///< a missing file is created (empty); an existing one is opened with its content kept
        Truncate,        ///< a missing file is created, an existing one is emptied: for writing a new recording
        ReadOnly         ///< the file must exist and is never changed: write() does nothing (for replaying a recording)
    };

    /// @param fileName path of the file; the directory must exist
    /// @param mode see OpenMode
    /// @throws std::runtime_error when the file cannot be opened (or created)
    /// the pause of a read of a replayed recording, so frames do not fly by (cut down by the timeout of the read)
    static constexpr std::chrono::milliseconds PacingDelay{20};

    explicit BinaryFile(const std::string& fileName, OpenMode mode = OpenMode::Existing);
    ~BinaryFile() noexcept override = default;

    /// @brief tries to  an i/o stream
    void open() override;

    /// @brief reads data from the binary file. The data is always there, so the timeout is only an upper limit of the pause
    ///        which paces a replayed recording like a lidar (PacingDelay): a read with a timeout of 0 does not wait at all.
    /// @param ptr pointer to data to read from
    /// @param size size of data to read
    /// @param millis the longest the read may wait
    /// @returns the number of bytes actually read: less than size when the file ends (0 at its end). Reading again after the
    ///          end was reached throws std::runtime_error.
    unsigned int read(void* ptr, unsigned int size, const std::chrono::milliseconds millis = std::chrono::milliseconds::max()) const noexcept(false) override;

    /// @brief write data to binary file when available
    /// @param ptr pointer to data to write
    /// @param size size of data to write
    void write(const void* ptr, unsigned int size, bool discardOutput = true) const override;

    /// @brief closes stream
    void close() const noexcept override;

    BinaryFile(const BinaryFile& ) = delete;
    BinaryFile& operator = (const BinaryFile& ) = delete;
    BinaryFile(BinaryFile&& ) = delete;
    BinaryFile& operator = (BinaryFile&& ) = delete;

private:
    mutable std::fstream fStream;
    bool readOnly{false};
};

} // namespace lidar_viewer::dev::io

#endif //LIDAR_VIEWER_BINARYFILE_H
