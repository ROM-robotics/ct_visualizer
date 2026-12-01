cmake_minimum_required(VERSION 3.8)
project(ct_visualizer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rom_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


add_executable(ct_visualizer_trajectory_path_publisher
        ./src/trajectory_path_publisher.cpp
)

ament_target_dependencies(ct_visualizer_trajectory_path_publisher
        rclcpp
        nav_msgs
        geometry_msgs
        px4_msgs
        tf2
        tf2_ros
)

add_executable(ct_visualizer_drone_visualizer
        ./src/drone_visualizer.cpp
)

ament_target_dependencies(ct_visualizer_drone_visualizer
        rclcpp
        sensor_msgs
        px4_msgs
        cv_bridge
)

target_include_directories(ct_visualizer_drone_visualizer PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(ct_visualizer_drone_visualizer ${OpenCV_LIBS} Qt5::Widgets)

install(TARGETS
        ct_visualizer_trajectory_path_publisher
        ct_visualizer_drone_visualizer
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch/
        DESTINATION share/${PROJECT_NAME}/launch)

install(DIRECTORY layout/
        DESTINATION share/${PROJECT_NAME}/layout)

install(DIRECTORY rviz/
        DESTINATION share/${PROJECT_NAME}/rviz)

install(DIRECTORY config/
        DESTINATION share/${PROJECT_NAME}/config)


ament_package()
