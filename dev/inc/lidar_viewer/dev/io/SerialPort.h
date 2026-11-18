#ifndef LIDAR_VIEWER_SERIALPORT_H
#define LIDAR_VIEWER_SERIALPORT_H

#include "lidar_viewer/dev/io/IoStreamBase.h"

#include <atomic>
#include <chrono>
#include <string>

namespace lidar_viewer::dev::io
{

/// @brief simple RAII based serial port controller for unix stream
class SerialPort
        : public IoStreamBase
{
public:
    explicit SerialPort(const std::string& fileName);
    explicit SerialPort(const std::string& fileName, const unsigned int baudRate);
    ~SerialPort() noexcept override;

    /// @brief wrapper around system open function
    [[nodiscard]] int open(const std::string& fileName) const;

    /// @brief wrapper around system open function
    void open() override;

    /// @brief configures serial port, sets 8N1 type of communication
    /// @param baudRate serial port baud rate, can be of any type, but takes into account regular types defined in termios-baud.h
    void configure(const unsigned int baudRate) const;

    /// @brief tries to read data from serial port up until a certain timeout expires
    /// @param ptr pointer to data to read from
    /// @param size size of data to read
    /// @param millis timeout
    unsigned int read(void* ptr, unsigned int size, const std::chrono::milliseconds millis = std::chrono::milliseconds::max()) const noexcept(false) override;

    /// @brief write data to serial port when available
    /// @param ptr pointer to data to write
    /// @param size size of data to write
    void write(const void* ptr, unsigned int size, bool discardOutput = false) const override;

    /// @brief closes the file descriptor, once: later calls (and the destructor) do nothing. It must not be called while
    /// another thread is still reading or writing: stop and join that thread first.
    void close() const noexcept override;

    /// @brief sets file descriptor, only for the setup, before any other thread uses the port
    /// @param fd file descriptor
    void setFd(const int fd);

    SerialPort(const SerialPort& ) = delete;
    SerialPort& operator = (const SerialPort& ) = delete;
    SerialPort(SerialPort&& ) = delete;
    SerialPort& operator = (SerialPort&& ) = delete;

private:

    int fd;
    mutable std::atomic<bool> fdClosed{false};   // per port, not shared with the other ports
};

} // namespace lidar_viewer::dev::io

#endif // LIDAR_VIEWER_SERIALPORT_H
