cmake_minimum_required(VERSION 3.16)
project(topic_handoff)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/Sample.msg")
rosidl_get_typesupport_target(typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(probe probe.cpp)
target_compile_features(probe PRIVATE cxx_std_17)
target_compile_options(probe PRIVATE -Wall -Wextra)
target_link_libraries(probe PRIVATE rclcpp::rclcpp "${typesupport_target}")
install(TARGETS probe DESTINATION lib/${PROJECT_NAME})
ament_package()
