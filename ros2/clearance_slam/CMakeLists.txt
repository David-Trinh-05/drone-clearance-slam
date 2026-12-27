cmake_minimum_required(VERSION 3.16)
project(clearance_slam)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(GTSAM 4.2 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LoopCandidate.msg" "srv/PushKeyframe.srv" "srv/PushScan.srv"
  DEPENDENCIES std_msgs geometry_msgs nav_msgs sensor_msgs)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(graph_core STATIC src/backend.cpp src/solve.cpp)
target_compile_features(graph_core PUBLIC cxx_std_17)
target_compile_options(graph_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(graph_core PUBLIC src PRIVATE ../../slam/gtsam)
target_link_libraries(graph_core PUBLIC Eigen3::Eigen PRIVATE gtsam TBB::tbb)

add_executable(graph_node src/node.cpp)
target_compile_options(graph_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(graph_node rclcpp rcl_interfaces geometry_msgs std_srvs tf2_ros)
target_link_libraries(graph_node graph_core "${typesupport}" TBB::tbb)
install(TARGETS graph_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/demo.py DESTINATION lib/${PROJECT_NAME} RENAME demo)
# Keep the existing Python front end private to this executable.
install(PROGRAMS scripts/scan_node.py DESTINATION lib/${PROJECT_NAME} RENAME scan_node)
foreach(module IN ITEMS activation geometric_gate geometry_candidates geometry_structure
    geometry_study graph height_check loop_stress native_graph observability place_data
    place_index place_registration place_study robust_report robust_study temporal_gate
    transfer_data transfer_loops yaw_model yaw_study ros_keyframe)
  install(FILES ../../slam/${module}.py DESTINATION lib/${PROJECT_NAME}/slam)
endforeach()
install(FILES ../../results/slam/calibration/model.json ../../results/slam/place/calibration.json
        DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_backend test/backend.cpp)
  target_link_libraries(test_backend PRIVATE graph_core)
  add_test(NAME backend COMMAND test_backend)
endif()
ament_export_dependencies(rosidl_default_runtime)
ament_package()
