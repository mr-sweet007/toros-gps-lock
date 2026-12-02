cmake_minimum_required(VERSION 3.16)
project(toros_gps_lock LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. Bagimsiz Cekirdek C++17 GPS Lock Kutuphanesi (hem ROS 2 hem Standalone SITL tarafindan paylasilir)
add_library(toros_gps_lock_core
  src/core/target_selector.cpp
  src/core/target_predictor.cpp
  src/core/guidance_controller.cpp
  src/core/safety_filter.cpp
  src/core/sitl_validator.cpp
  src/core/gps_lock_engine.cpp
)
target_include_directories(toros_gps_lock_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# 2. Dogrudan ArduPlane SITL + Gazebo MAVLink kosucusu (harici kutuphane gerektirmez)
find_package(Threads REQUIRED)
add_executable(gps_lock_sitl_runner src/standalone/gps_lock_sitl_runner.cpp)
target_link_libraries(gps_lock_sitl_runner PRIVATE toros_gps_lock_core Threads::Threads)

# 3. C++ Birim ve Kinematik Kapali Cevrim Testleri
enable_testing()
add_executable(test_gps_lock test/test_gps_lock.cpp)
target_link_libraries(test_gps_lock PRIVATE toros_gps_lock_core)
add_test(NAME test_gps_lock COMMAND test_gps_lock)

# 4. ROS 2 Ortami Kurulu ve Kaynaklanmissa (colcon build), ROS 2 C++ Dugumunu Otomatik Derle
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(mavros_msgs QUIET)
find_package(toros_interfaces QUIET)

if(ament_cmake_FOUND AND rclcpp_FOUND AND mavros_msgs_FOUND AND toros_interfaces_FOUND)
  message(STATUS "[toros_gps_lock] ROS 2 + MAVROS2 bulundu -> gps_lock_ros2_node derleniyor.")
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)

  add_executable(gps_lock_ros2_node src/ros2/gps_lock_ros2_node.cpp)
  target_link_libraries(gps_lock_ros2_node toros_gps_lock_core)
  ament_target_dependencies(gps_lock_ros2_node
    rclcpp
    std_msgs
    sensor_msgs
    mavros_msgs
    toros_interfaces
  )

  install(TARGETS
    toros_gps_lock_core
    gps_lock_sitl_runner
    gps_lock_ros2_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include/)
  install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}/)

  ament_package()
else()
  message(STATUS "[toros_gps_lock] Standalone CMake modu -> Cekirdek + SITL Runner + Testler derleniyor.")
endif()
