cmake_minimum_required(VERSION 3.16)
project(m3dgr_livox_preprocess)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(livox_ros_driver REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)

# Pure C++17 filtering and PointCloud2 packing library (zero ROS runtime dependency).
add_library(livox_filter SHARED
  src/livox_filter.cpp
)
target_include_directories(livox_filter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(livox_filter PRIVATE
  -Wall -Wextra -Wpedantic -Werror
)

# Composable ROS 2 Lifecycle node component.
add_library(livox_preprocess_component SHARED
  src/livox_preprocess_node.cpp
)
target_include_directories(livox_preprocess_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(livox_preprocess_component
  livox_filter
)
ament_target_dependencies(livox_preprocess_component
  lifecycle_msgs
  livox_ros_driver
  livox_ros_driver2
  rclcpp
  rclcpp_components
  rclcpp_lifecycle
  sensor_msgs
)
target_compile_options(livox_preprocess_component PRIVATE
  -Wall -Wextra -Wpedantic -Werror
)
rclcpp_components_register_node(livox_preprocess_component
  PLUGIN "m3dgr_livox_preprocess::LivoxPreprocessNode"
  EXECUTABLE livox_preprocess_component_node
)

# Standalone Lifecycle node executable.
add_executable(livox_preprocess_node
  src/livox_preprocess_main.cpp
)
target_link_libraries(livox_preprocess_node
  livox_preprocess_component
)
ament_target_dependencies(livox_preprocess_node
  rclcpp
  rclcpp_lifecycle
)
target_compile_options(livox_preprocess_node PRIVATE
  -Wall -Wextra -Wpedantic -Werror
)

install(TARGETS
  livox_filter
  livox_preprocess_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS
  livox_preprocess_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_livox_filter test/test_livox_filter.cpp)
  target_link_libraries(test_livox_filter livox_filter)
  target_compile_options(test_livox_filter PRIVATE
    -Wall -Wextra -Wpedantic -Werror
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(livox_filter livox_preprocess_component)
ament_package()
