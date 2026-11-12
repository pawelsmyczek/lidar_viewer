set(NAME lidar_icp_offline)

add_executable(${NAME} icp_offline.cxx)

target_link_libraries(${NAME} PRIVATE lidar_viewer_device lidar_viewer_slam pthread)

add_executable(lidar_synthetic_recording synthetic_recording.cxx)

target_link_libraries(lidar_synthetic_recording PRIVATE lidar_viewer_device pthread)

add_executable(lidar_map_offline map_offline.cxx)

target_link_libraries(lidar_map_offline PRIVATE lidar_viewer_device lidar_viewer_slam pthread)

add_executable(lidar_depth_dump depth_dump.cxx)

target_link_libraries(lidar_depth_dump PRIVATE lidar_viewer_device pthread)
