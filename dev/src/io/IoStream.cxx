#include "lidar_viewer/dev/io/IoStream.h"

namespace lidar_viewer::dev::io
{

void IoStream::open()
{
    ioStreamBase->open();
}

unsigned int IoStream::read(void *ptr, unsigned int size, const std::chrono::milliseconds millis) const noexcept(false)
{
    return ioStreamBase->read(ptr, size, millis);
}

void IoStream::write(const void *ptr, unsigned int size, bool discardOutput) const
{
    ioStreamBase->write(ptr, size, discardOutput);
}

void IoStream::close() const
{
    ioStreamBase->close();
}

IoStream::~IoStream() noexcept
{
    try
    {
        if(!ioStreamBase)
        {
            return ;
        }
        ioStreamBase->close();
    }
    catch ( ... )
    { /*NOOP*/ }
}

} // namespace lidar_viewer::dev::io


