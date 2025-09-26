cmake_minimum_required(VERSION 3.8)
project(my_cpp_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)    # 新增：OpenCV与ROS图像转换
find_package(image_transport REQUIRED)  # 新增：图像传输工具
find_package(OpenCV REQUIRED)  
find_package(sensor_msgs REQUIRED) 
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)    # 新增：OpenCV库



include_directories(
  ${PROJECT_SOURCE_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(video_publisher
  src/video_publisher.cpp
)
ament_target_dependencies(video_publisher
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  OpenCV
)
file(GLOB ARMOR_DETECT_SRC
  ${CMAKE_CURRENT_SOURCE_DIR}/src/Armor/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/AngleSolver/*.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/src/armor_detector.cpp
)
add_executable(armor_detector
  ${ARMOR_DETECT_SRC}
)
ament_target_dependencies(armor_detector
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  OpenCV
  tf2
  tf2_ros
)

# 只安装当前节点的可执行文件
install(TARGETS
  video_publisher
  armor_detector
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY launch/  # 源目录：功能包内的launch文件夹
  DESTINATION share/${PROJECT_NAME}/launch/  # 目标目录：安装路径下的launch文件夹
)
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
ament_package()
