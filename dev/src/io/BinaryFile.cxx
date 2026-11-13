#include "lidar_viewer/dev/io/BinaryFile.h"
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

unsigned int BinaryFile::read(void *ptr, unsigned int size, const std::chrono::milliseconds ) const noexcept(false)
{
    if(fStream.eof())
    {
        throw std::runtime_error{"BinaryFile::read : reached EOF"};
    }
    fStream.read(reinterpret_cast<char*>(ptr), size);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    return size;
}

void BinaryFile::write(const void *ptr, unsigned int size, bool discardOutput) const
{
    if(discardOutput || readOnly)
    {
        return ;
    }
    fStream.write(reinterpret_cast<const char*>(ptr), size);
    fStream.flush();
}

void BinaryFile::close() const noexcept
{ /*NOOP*/}

} // dev::lidar_viewer