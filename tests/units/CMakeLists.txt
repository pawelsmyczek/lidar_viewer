set(NAME lidar_viewer_unit_test)

find_package(GTest REQUIRED)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} --coverage -O0 -fprofile-arcs -ftest-coverage")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fprofile-arcs -ftest-coverage")

add_executable(${NAME}
        dev/io/StaturOrTest.cxx
        dev/io/BinaryFileTest.cxx
        dev/cyglidar/CygLidarD1Test.cxx
        dev/cyglidar/CyglidarFrameTest.cxx
        dev/cyglidar/DepthImageDecoderTest.cxx
        dev/cyglidar/CygLidarD1ReadTest.cxx
        dev/cyglidar/SinksTest.cxx
        dev/io/IoStreamTest.cxx
        dev/io/SerialPortTest.cxx
        dev/cyglidar/DepthImageReaderTest.cxx
        dev/cyglidar/FrameWriterTest.cxx
        dev/io/TimestampTest.cxx
        dev/cyglidar/FrameTimestampTest.cxx
        dev/io/TimestampFileTest.cxx
        dev/cyglidar/FrameWriterTimestampTest.cxx
        geometry/BoxTest.cxx
        geometry/DownSampleTest.cxx
        geometry/DepthImageToMetricPointCloudTest.cxx
        geometry/DepthImageNormalsTest.cxx
        geometry/EstimateRigidTransformTest.cxx
        geometry/GetDepthImageToPointCloudProcessorTest.cxx
        geometry/IcpTest.cxx
        geometry/IcpPointToPlaneTest.cxx
        geometry/OctreeTest.cxx
        geometry/OctreeFromPointCloudTest.cxx
        geometry/OctreeIteratorTest.cxx
        geometry/UtilitiesTest.cxx
        geometry/VoxelMapTest.cxx
        geometry/ScreenRangesTest.cxx
        geometry/Transform3DTest.cxx
        geometry/TransformPointCloudTest.cxx
        linalg/MatrixTest.cxx
        linalg/PointTest.cxx
        linalg/SvdTest.cxx
        linalg/SymmetricEigenTest.cxx
        slam/LidarOdometryTest.cxx
        slam/LidarMapperTest.cxx
        slam/PoseGraphTest.cxx
        slam/LoopClosureTest.cxx
        slam/LidarOdometryPlaneTest.cxx
        linalg/VectorTest.cxx
        ui/ViewerTest.cxx
        ui/DisplayManagerTest.cxx
        ui/DisplayFlatDepthImageTest.cxx)

target_link_libraries(${NAME}
        GTest::GTest
        GTest::Main
        GTest::gmock
        lidar_viewer_device
        lidar_viewer_ui
        lidar_viewer_geometry
        lidar_viewer_linalg
        lidar_viewer_slam)

enable_testing()

add_test(NAME ${NAME} COMMAND ${NAME} --gtest_output=xml:${CMAKE_BINARY_DIR}/test_reports/report.xml)

