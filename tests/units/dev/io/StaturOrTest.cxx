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

} // namespace lidar_viewer::tests::units
