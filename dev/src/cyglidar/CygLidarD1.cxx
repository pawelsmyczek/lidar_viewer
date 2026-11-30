#include "lidar_viewer/dev/cyglidar/CygLidarD1.h"
#include "lidar_viewer/dev/cyglidar/CygLidarFrame.h"
#include "lidar_viewer/dev/cyglidar/DepthImageDecoder.h"

#include <iostream>
#include <stdexcept>

using namespace std::chrono_literals;
using namespace std::string_literals;

namespace
{

enum RequestTypes
{
    DeviceInfo = 0x10u,
    Run2DMOde = 0x1u,
    Run3DMode = 0x8u,
    RunDualMode = 0x7u,
    Stop = 0x2u,
    SetLightPulseDuration = 0xCu,
    SetFreqChannel = 0xFu,
    SetSensitivity = 0x11u,
    BaudRate = 0x12u
};

/// reads a frame into the result and decodes it, all in the storage of the result
template < class Decoded, class Decode >
lidar_viewer::dev::io::StatusOr<Decoded> readAndDecode(lidar_viewer::dev::io::IoStream& ioStream, Decode decode)
{
    lidar_viewer::dev::io::StatusOr<Decoded> result;
    auto& decoded = result.value();
    if (lidar_viewer::dev::cyglidar::read(ioStream, decoded.frame) == lidar_viewer::dev::io::Status::BAD)
    {
        result.setError(lidar_viewer::dev::io::Status::BAD);
        return result;
    }
    decode(decoded.frame, decoded.image);
    return result;
}

} // namespace

namespace lidar_viewer::dev::cyglidar
{

CygLidarD1::PulseDuration::PulseDuration(
        PulseMode pulseMode, uint16_t duration_)
        : duration{duration_}
{
    duration |= static_cast<uint16_t>(pulseMode);
}

CygLidarD1::PulseDuration::PulseDuration()
: PulseDuration{PulseMode::Fixed3D, 1u}   // what the sensor got by default since the beginning (0x4001): the calibration is made with it
{ }

uint16_t CygLidarD1::PulseDuration::get() const
{
    return duration;
}

CygLidarD1::CygLidarD1(io::IoStream& _ioStream)
: ioStream{_ioStream}
{ }

CygLidarD1::~CygLidarD1() noexcept
{
    try
    {
        stop();
    }
    catch (std::exception& e)
    {
        std::cerr << "Error stopping lidar : " << e.what() << '\n';
    }
    catch (...)
    {
        std::cerr << "Unknown error stopping CygLidarD1\n";
    }
}

static std::ostream& operator << (std::ostream& outStream, const Frame<7>& deviceInfo)
{
    for ( const auto value: *deviceInfo.payload() )
    {
        outStream << std::to_string(value) << '.';
    }
    return outStream;
}

void CygLidarD1::printDeviceInfo() const
{
    using Resp = Frame<7u>;
    write(Req2({RequestTypes::DeviceInfo, 0x00u}), ioStream);

    auto ret = read<Resp>(ioStream);
    if (ret.ok())
    {
        auto& retPayload = ret.value();
        std::cout << "Device info: " << retPayload << "\n";
    }
    else
    {
        std::cerr << "Error reading device info \n";
    }
}

void CygLidarD1::configure(const Config cfg) const
{
    write( Req2({RequestTypes::BaudRate, static_cast<uint8_t>(cfg.baudRate)} ), ioStream );
    const auto pulseDuration = cfg.pulseDuration.get();
    write( Req3({RequestTypes::SetLightPulseDuration, static_cast<uint8_t>(pulseDuration & 0xffu),
            static_cast<uint8_t>((pulseDuration & 0xff00u) >> 8u)} ), ioStream );
    write( Req2({RequestTypes::SetFreqChannel, static_cast<uint8_t>(cfg.frequencyCh)} ), ioStream );
    write( Req2({RequestTypes::SetSensitivity, static_cast<uint8_t>(cfg.sensitivity)} ), ioStream );
}

void CygLidarD1::run(Mode mode) const
{
    write(Req2( {static_cast<uint8_t>(mode), 0x00u} ), ioStream);
}

io::StatusOr<DecodedFrame3D> CygLidarD1::read3d() const
{
    return readAndDecode<DecodedFrame3D>(ioStream, decode3d);
}

io::StatusOr<DecodedFrame2D> CygLidarD1::read2d() const
{
    return readAndDecode<DecodedFrame2D>(ioStream, decode2d);
}

void CygLidarD1::stop() const
{
    write(Req2( {0x02, 0x00u} ),ioStream);
}

} // namespace lidar_viewer::dev::cyglidar
