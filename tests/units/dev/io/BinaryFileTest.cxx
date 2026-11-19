#include "lidar_viewer/dev/io/BinaryFile.h"
#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>


namespace lidar_viewer::tests::units
{

using namespace std::string_literals;

TEST(BinaryFileTest, TestBinaryFileOpenOkCase)
{
    const auto dummyBinaryFile = "dummy.bin"s;
    ::system(("touch " + dummyBinaryFile).c_str());
    ASSERT_NO_THROW(lidar_viewer::dev::io::BinaryFile{"dummy.bin"});
    ::system(("rm " + dummyBinaryFile).c_str());
}

TEST(BinaryFileTest, TestBinaryFileOpenFailCase)
{
    ASSERT_THROW(lidar_viewer::dev::io::BinaryFile{"NonExistingFile"},
                 std::runtime_error);
}

TEST(BinaryFileTest, TestBinaryFileReadWriteOkCase)
{
    const auto dummyBinaryFile = "dummy.bin"s;
    constexpr auto expectedValue = 2137;
    ::system(("touch " + dummyBinaryFile).c_str());
    // write
    {
        lidar_viewer::dev::io::BinaryFile binaryFile{"dummy.bin"};
        binaryFile.write(&expectedValue, sizeof(expectedValue), false);
    }

    // read back
    {
        std::remove_const_t<decltype(expectedValue)> returnedValue{};
        lidar_viewer::dev::io::BinaryFile binaryFile{"dummy.bin"};
        ASSERT_EQ(sizeof(returnedValue), binaryFile.read(&returnedValue, sizeof(returnedValue), {}));
        ASSERT_EQ(expectedValue, returnedValue);
    }
    ::system(("rm " + dummyBinaryFile).c_str());
}

TEST(BinaryFileTest, TestBinaryFileReadWriteDiscardOutputTrue)
{
    const auto dummyBinaryFile = "dummy.bin"s;
    constexpr auto expectedValue = 0;
    ::system(("touch " + dummyBinaryFile).c_str());
    // write
    {
        lidar_viewer::dev::io::BinaryFile binaryFile{"dummy.bin"};
        binaryFile.write(&expectedValue, sizeof(expectedValue), true);
    }

    // read back, don't check size returned
    {
        std::remove_const_t<decltype(expectedValue)> returnedValue{};
        lidar_viewer::dev::io::BinaryFile binaryFile{"dummy.bin"};
        binaryFile.read(&returnedValue, sizeof(returnedValue), {});
        ASSERT_EQ(expectedValue, returnedValue);
    }
    ::system(("rm " + dummyBinaryFile).c_str());
}

TEST(BinaryFileTest, TestBinaryFileReadEof)
{
    const auto dummyBinaryFile = "dummy.bin"s;
    std::array<uint8_t, 2> dummyArray{};
    ::system(("touch " + dummyBinaryFile).c_str());
    lidar_viewer::dev::io::BinaryFile binaryFile{"dummy.bin"};
    // first pass
    binaryFile.read(&dummyArray, sizeof(dummyArray), {});
    // shall throw
    ASSERT_THROW(binaryFile.read(&dummyArray, sizeof(dummyArray), {}), std::runtime_error);
    ::system(("rm " + dummyBinaryFile).c_str());
}

TEST(BinaryFileTest, ReadReturnsTheNumberOfBytesReallyRead)
{
    const auto fileName = "short_read.bin"s;
    std::filesystem::remove(fileName);
    std::ofstream{fileName, std::ios::binary} << "abc";
    {
        lidar_viewer::dev::io::BinaryFile binaryFile{fileName, lidar_viewer::dev::io::BinaryFile::OpenMode::ReadOnly};
        std::array<char, 8> buffer{};

        EXPECT_EQ(binaryFile.read(buffer.data(), 2, {}), 2u);     // whole
        EXPECT_EQ(binaryFile.read(buffer.data(), 8, {}), 1u);     // cut short by the end of the file
        EXPECT_EQ(buffer[0], 'c');
        EXPECT_THROW(binaryFile.read(buffer.data(), 8, {}), std::runtime_error);   // after the end was reached
    }
    std::filesystem::remove(fileName);
}

TEST(BinaryFileTest, ReadAtTheEndOfTheFileReturnsZero)
{
    const auto fileName = "empty_read.bin"s;
    std::filesystem::remove(fileName);
    std::ofstream{fileName, std::ios::binary};
    {
        lidar_viewer::dev::io::BinaryFile binaryFile{fileName, lidar_viewer::dev::io::BinaryFile::OpenMode::ReadOnly};
        char byte{};

        EXPECT_EQ(binaryFile.read(&byte, 1, {}), 0u);
    }
    std::filesystem::remove(fileName);
}

TEST(BinaryFileTest, TheTimeoutOfTheReadLimitsThePacingDelay)
{
    using lidar_viewer::dev::io::BinaryFile;
    using std::chrono::milliseconds;
    const auto fileName = "delay.bin"s;
    std::filesystem::remove(fileName);
    std::ofstream{fileName, std::ios::binary} << std::string(200, 'x');
    {
        BinaryFile file{fileName, BinaryFile::OpenMode::ReadOnly};
        char byte{};
        const auto timeRead = [&](milliseconds timeout)
        {
            const auto start = std::chrono::steady_clock::now();
            file.read(&byte, 1, timeout);
            return std::chrono::steady_clock::now() - start;
        };

        EXPECT_LT(timeRead(milliseconds{0}), milliseconds{10});            // no waiting asked for
        EXPECT_GE(timeRead(milliseconds{1000}), BinaryFile::PacingDelay);  // paced like a lidar
        EXPECT_GE(timeRead(milliseconds::max()), BinaryFile::PacingDelay); // the default timeout
        const auto limited = timeRead(milliseconds{3});
        EXPECT_GE(limited, milliseconds{3});
        EXPECT_LT(limited, BinaryFile::PacingDelay);                       // cut down by the timeout
    }
    std::filesystem::remove(fileName);
}

namespace
{

/// a file in the working directory which is removed when the test ends
struct TemporaryFile
{
    explicit TemporaryFile(std::string fileName, const std::string& content = {})
        : name{std::move(fileName)}
    {
        std::filesystem::remove(name);
        if (!content.empty())
        {
            std::ofstream{name, std::ios::binary} << content;
        }
    }
    ~TemporaryFile() { std::filesystem::remove(name); }

    [[nodiscard]] std::string content() const
    {
        std::ifstream file{name, std::ios::binary};
        return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
    }

    std::string name;
};

using lidar_viewer::dev::io::BinaryFile;
using OpenMode = lidar_viewer::dev::io::BinaryFile::OpenMode;

} // namespace

TEST(BinaryFileOpenModeTest, ExistingModeFailsForAMissingFile)
{
    const TemporaryFile file{"binaryfile_mode_test.bin"};

    EXPECT_THROW(BinaryFile(file.name, OpenMode::Existing), std::runtime_error);
    EXPECT_FALSE(std::filesystem::exists(file.name)) << "nothing was created";
}

TEST(BinaryFileOpenModeTest, CreateIfMissingCreatesTheFile)
{
    const TemporaryFile file{"binaryfile_mode_test.bin"};

    EXPECT_NO_THROW(BinaryFile(file.name, OpenMode::CreateIfMissing));

    EXPECT_TRUE(std::filesystem::exists(file.name));
    EXPECT_EQ(std::filesystem::file_size(file.name), 0u);
}

TEST(BinaryFileOpenModeTest, CreateIfMissingKeepsTheContentOfAnExistingFile)
{
    const TemporaryFile file{"binaryfile_mode_test.bin", "recorded"};

    EXPECT_NO_THROW(BinaryFile(file.name, OpenMode::CreateIfMissing));

    EXPECT_EQ(file.content(), "recorded");
}

TEST(BinaryFileOpenModeTest, TruncateCreatesAMissingFileAndEmptiesAnExistingOne)
{
    const TemporaryFile fresh{"binaryfile_mode_test.bin"};
    EXPECT_NO_THROW(BinaryFile(fresh.name, OpenMode::Truncate));
    EXPECT_EQ(std::filesystem::file_size(fresh.name), 0u);

    const TemporaryFile old{"binaryfile_mode_test2.bin", "an older, longer recording"};
    EXPECT_NO_THROW(BinaryFile(old.name, OpenMode::Truncate));
    EXPECT_EQ(old.content(), "");
}

TEST(BinaryFileOpenModeTest, CreatingFailsInAMissingDirectoryWithAHelpfulMessage)
{
    try
    {
        BinaryFile file{"no_such_directory_for_the_test/file.bin", OpenMode::Truncate};
        FAIL() << "expected an exception";
    }
    catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string{e.what()}.find("directory"), std::string::npos) << e.what();
    }
}

TEST(BinaryFileOpenModeTest, ReadOnlyFailsForAMissingFileAndCreatesNothing)
{
    const TemporaryFile file{"binaryfile_mode_test.bin"};

    EXPECT_THROW(BinaryFile(file.name, OpenMode::ReadOnly), std::runtime_error);
    EXPECT_FALSE(std::filesystem::exists(file.name));
}

TEST(BinaryFileOpenModeTest, ReadOnlyReadsTheContent)
{
    const TemporaryFile file{"binaryfile_mode_test.bin", "ABCD"};
    BinaryFile binaryFile{file.name, OpenMode::ReadOnly};
    std::array<char, 4> buffer{};

    EXPECT_EQ(binaryFile.read(buffer.data(), 4, {}), 4u);

    EXPECT_EQ(std::string(buffer.data(), 4), "ABCD");
}

TEST(BinaryFileOpenModeTest, ReadOnlyNeverChangesTheFileWhateverIsWrittenToIt)
{
    // closing the viewer sends the stop request of the lidar to its input, which can be a recording being replayed
    const TemporaryFile file{"binaryfile_mode_test.bin", "ABCDEFGH"};
    {
        BinaryFile binaryFile{file.name, OpenMode::ReadOnly};
        const std::array<std::uint8_t, 8> stopRequest{0x5a, 0x77, 0xff, 0x02, 0x00, 0x02, 0x00, 0x00};
        binaryFile.write(stopRequest.data(), stopRequest.size(), false);   // not asked to discard
        std::array<char, 2> buffer{};
        binaryFile.read(buffer.data(), 2, {});
        binaryFile.write(stopRequest.data(), stopRequest.size(), false);   // after a read as well
    }

    EXPECT_EQ(file.content(), "ABCDEFGH");
}

TEST(BinaryFileOpenModeTest, WritingStillWorksInTheOtherModes)
{
    const TemporaryFile file{"binaryfile_mode_test.bin"};
    {
        BinaryFile binaryFile{file.name, OpenMode::Truncate};
        binaryFile.write("XYZ", 3, false);
    }

    EXPECT_EQ(file.content(), "XYZ");
}

} // namespace lidar_viewer::tests::units
