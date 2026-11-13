set(NAME lidar_viewer_device)

add_library(${NAME} STATIC)

target_sources(${NAME} PRIVATE
        src/io/BinaryFile.cxx
        src/io/IoStream.cxx
        src/io/SerialPort.cxx
        src/cyglidar/CygLidarD1.cxx
        src/io/CustomBaudrateSetter.cxx)

target_include_directories(${NAME} PUBLIC inc)

target_link_libraries(${NAME} PRIVATE pthread)
