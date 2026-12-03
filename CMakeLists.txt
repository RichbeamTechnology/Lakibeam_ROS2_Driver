cmake_minimum_required(VERSION 3.8)
project(lakibeam1)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Keep the original executable and launch files available by default.
option(BUILD_LEGACY_DRIVER "Build the original LakiBeam1/S/L driver" ON)
if(BUILD_LEGACY_DRIVER)
  find_package(CURL REQUIRED)
  add_executable(${PROJECT_NAME}_scan_node src/lakibeam1_scan.cpp src/remote.cpp)
  target_link_libraries(${PROJECT_NAME}_scan_node ${CURL_LIBRARIES})
  target_include_directories(${PROJECT_NAME}_scan_node PRIVATE ${CURL_INCLUDE_DIRS})
  ament_target_dependencies(${PROJECT_NAME}_scan_node rclcpp sensor_msgs std_msgs)
  install(TARGETS ${PROJECT_NAME}_scan_node DESTINATION lib/${PROJECT_NAME})
endif()

add_library(lakibeam1h_decoder STATIC src/lakibeam1h_decoder.cpp)
target_include_directories(lakibeam1h_decoder PUBLIC include)
target_compile_features(lakibeam1h_decoder PUBLIC cxx_std_14)
add_executable(lakibeam1h_node src/lakibeam1h_node.cpp)
target_link_libraries(lakibeam1h_node lakibeam1h_decoder)
ament_target_dependencies(lakibeam1h_node rclcpp rcl_interfaces sensor_msgs std_msgs)
install(TARGETS lakibeam1h_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz docs DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_lakibeam1h_decoder tests/test_lakibeam1h_decoder.cpp)
  target_link_libraries(test_lakibeam1h_decoder lakibeam1h_decoder)
  # These checks use assert and must also run in Release builds.
  target_compile_options(test_lakibeam1h_decoder PRIVATE -UNDEBUG)
  add_test(NAME lakibeam1h_decoder COMMAND test_lakibeam1h_decoder)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME lakibeam1h_ros2
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ros2.py
      --node $<TARGET_FILE:lakibeam1h_node>)
  set_tests_properties(lakibeam1h_ros2 PROPERTIES TIMEOUT 120)
endif()

ament_package()
