cmake_minimum_required(VERSION 3.8)
project(my_package)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(webots_ros2_driver REQUIRED)
find_package(pluginlib REQUIRED)

# 編譯 C++ 外掛
add_library(MyRobotDriver SHARED src/MyRobotDriver.cpp)
target_include_directories(MyRobotDriver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(MyRobotDriver rclcpp geometry_msgs webots_ros2_driver pluginlib)

# 註冊外掛說明書
pluginlib_export_plugin_description_file(webots_ros2_driver my_robot_driver.xml)

# 安裝 C++ 執行檔
install(TARGETS MyRobotDriver
  DESTINATION lib/${PROJECT_NAME}
)

# 【這是最關鍵的一段！】安裝所有地圖、啟動檔和資源
install(DIRECTORY
  include
  launch
  worlds
  resource
  DESTINATION share/${PROJECT_NAME}
)

ament_package()