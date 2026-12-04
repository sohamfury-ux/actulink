cmake_minimum_required(VERSION 3.16)
project(actulink_hardware LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(actulink REQUIRED)

add_library(actulink_hardware SHARED src/actulink_system.cpp)
target_compile_features(actulink_hardware PUBLIC cxx_std_17)
ament_target_dependencies(actulink_hardware hardware_interface pluginlib rclcpp rclcpp_lifecycle)
target_link_libraries(actulink_hardware actulink::actulink)
pluginlib_export_plugin_description_file(hardware_interface actulink_hardware.xml)

install(TARGETS actulink_hardware LIBRARY DESTINATION lib)
install(DIRECTORY urdf config launch DESTINATION share/${PROJECT_NAME})

ament_package()
