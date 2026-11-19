#include "lidar_viewer/dev/io/StatusOr.h"
#include "lidar_viewer/dev/io/BinaryFile.h"
#include <gtest/gtest.h>

namespace lidar_viewer::tests::units
{

TEST(StatusOrTest, MakeStatusOr)
{
    using namespace lidar_viewer::dev::io;
    StatusOr<int> MyIntStatus{MakeStatusOr<int>(10)};
    EXPECT_EQ(MyIntStatus.value(), 10);
}

TEST(StatusOrTest, DefaultIsAValidDefaultValueToFillInPlace)
{
    using namespace lidar_viewer::dev::io;
    StatusOr<int> result;
    ASSERT_TRUE(result.ok());
    EXPECT_EQ(result.value(), 0);
    result.value() = 7;
    EXPECT_EQ(result.value(), 7);
}

TEST(StatusOrTest, SetErrorTurnsAValidObjectIntoAnError)
{
    using namespace lidar_viewer::dev::io;
    StatusOr<int> result;
    result.setError(Status::BAD);
    EXPECT_FALSE(result.ok());
    EXPECT_EQ(result.error(), Status::BAD);
    EXPECT_THROW(result.value(), std::runtime_error);
}

TEST(StatusOrTest, ErrorOfAValidObjectThrows)
{
    using namespace lidar_viewer::dev::io;
    EXPECT_THROW(StatusOr<int>{3}.error(), std::runtime_error);
}

enum class CustomStatus { Fine, Timeout };

TEST(StatusOrTest, CustomStatusType)
{
    using namespace lidar_viewer::dev::io;
    StatusOr<int, CustomStatus> ok{5};
    EXPECT_TRUE(ok.ok());
    StatusOr<int, CustomStatus> bad{CustomStatus::Timeout};
    EXPECT_FALSE(bad.ok());
    EXPECT_EQ(bad.error(), CustomStatus::Timeout);
    auto made = MakeStatusOrError<int>(CustomStatus::Timeout);
    EXPECT_EQ(made.error(), CustomStatus::Timeout);
}

} // namespace lidar_viewer::tests::units
