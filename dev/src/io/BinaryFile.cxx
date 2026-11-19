#include "lidar_viewer/dev/io/BinaryFile.h"
#include <algorithm>
#include <iostream>
#include <thread>

namespace lidar_viewer::dev::io
{

BinaryFile::BinaryFile(const std::string &fileName, OpenMode mode)
    : readOnly{mode == OpenMode::ReadOnly}
{
    constexpr auto readWrite = std::fstream::binary | std::fstream::in | std::fstream::out;
    if(readOnly)
    {
        fStream.open(fileName, std::fstream::binary | std::fstream::in);   // never opened for writing
    }
    else
    {
        // in | out | trunc creates a missing file and empties an existing one; without trunc a missing file is an error
        fStream.open(fileName, mode == OpenMode::Truncate ? readWrite | std::fstream::trunc : readWrite);
        if(!fStream.is_open() && mode == OpenMode::CreateIfMissing)
        {
            fStream.clear();
            fStream.open(fileName, readWrite | std::fstream::trunc);
        }
    }
    if(!fStream.is_open())
    {
        throw std::runtime_error{ "Unable to open file : " + fileName
                                  + (mode == OpenMode::Existing || mode == OpenMode::ReadOnly ? "" : " (does the directory exist?)") };
    }
}

void BinaryFile::open()
{ /*NOOP*/ }

unsigned int BinaryFile::read(void *ptr, unsigned int size, const std::chrono::milliseconds millis) const noexcept(false)
{
    if(fStream.eof())
    {
        throw std::runtime_error{"BinaryFile::read : reached EOF"};
    }
    fStream.read(static_cast<char*>(ptr), size);
    const auto bytesRead = static_cast<unsigned int>(fStream.gcount());
    if(const auto pause = std::min(PacingDelay, millis); pause.count() > 0)
    {
        std::this_thread::sleep_for(pause);
    }
    return bytesRead;
}

void BinaryFile::write(const void *ptr, unsigned int size, bool discardOutput) const
{
    if(discardOutput || readOnly)
    {
        return ;
    }
    fStream.write(static_cast<const char*>(ptr), size);
    fStream.flush();
}

void BinaryFile::close() const noexcept
{ /*NOOP*/}

} // dev::lidar_viewer