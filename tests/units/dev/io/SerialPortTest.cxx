#include "lidar_viewer/dev/io/SerialPort.h"

#include <gtest/gtest.h>

#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <stdexcept>
#include <string>

namespace lidar_viewer::tests::units
{

using dev::io::SerialPort;
using namespace std::chrono_literals;

namespace
{

size_t openDescriptors()
{
    size_t count = 0u;
    for ([[maybe_unused]] const auto& entry : std::filesystem::directory_iterator{"/proc/self/fd"})
    {
        ++count;
    }
    return count;
}

} // namespace

TEST(SerialPortTest, EveryPortClosesItsOwnDescriptor)
{
    const auto before = openDescriptors();
    {
        SerialPort first{"/dev/null"};
        SerialPort second{"/dev/null"};
        EXPECT_EQ(openDescriptors(), before + 2u);
    }
    EXPECT_EQ(openDescriptors(), before);   // a flag shared by all the ports used to leak the second one
}

TEST(SerialPortTest, ClosingTwiceClosesOnlyOnce)
{
    SerialPort first{"/dev/null"};
    first.close();
    SerialPort second{"/dev/null"};    // most likely gets the number just freed by the first

    first.close();                    // must not close the descriptor of the second port

    const uint8_t byte = 0x5au;
    EXPECT_NO_THROW(second.write(&byte, 1u));
}

TEST(SerialPortTest, DestructorAfterCloseDoesNotCloseAgain)
{
    SerialPort second{"/dev/null"};
    {
        SerialPort first{"/dev/null"};
        first.close();
        // the destructor of first runs here
    }
    const uint8_t byte = 0x5au;
    EXPECT_NO_THROW(second.write(&byte, 1u));
}

TEST(SerialPortTest, OpeningAMissingFileThrowsWithTheReason)
{
    try
    {
        SerialPort port{"/this/does/not/exist"};
        FAIL() << "should have thrown";
    }
    catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string{e.what()}.find("No such file"), std::string::npos) << e.what();
    }
}

TEST(SerialPortTest, ReadsWhatWasWrittenAndTimesOutQuietlyWhenIdle)
{
    const auto fifo = std::filesystem::temp_directory_path() / ("serial_port_test_" + std::to_string(::getpid()));
    ASSERT_EQ(::mkfifo(fifo.c_str(), 0600), 0);
    {
        SerialPort port{fifo.string()};
        std::array<uint8_t, 4> in{};

        testing::internal::CaptureStderr();
        EXPECT_EQ(port.read(in.data(), 4u, 10ms), 0u);      // nothing arrived: a timeout, not an error
        EXPECT_TRUE(testing::internal::GetCapturedStderr().empty());

        const std::array<uint8_t, 4> out{1u, 2u, 3u, 4u};
        port.write(out.data(), 4u);
        EXPECT_EQ(port.read(in.data(), 4u, 100ms), 4u);
        EXPECT_EQ(in, out);
    }
    std::filesystem::remove(fifo);
}

} // namespace lidar_viewer::tests::units
