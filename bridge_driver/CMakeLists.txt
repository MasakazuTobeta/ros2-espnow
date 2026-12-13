cmake_minimum_required(VERSION 3.16)
project(bridge_driver)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl REQUIRED)
find_package(rmw REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(action_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
add_executable(driver src/driver.cpp)
target_compile_features(driver PRIVATE cxx_std_17)
target_compile_definitions(driver PRIVATE BRIDGE_DISCOVERY_NLOHMANN)
target_compile_options(driver PRIVATE -Wall -Wextra)
target_link_libraries(driver PRIVATE
  rclcpp::rclcpp rcl::rcl rmw::rmw rcpputils::rcpputils
  rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
  std_srvs::std_srvs__rosidl_typesupport_cpp
  rcl_interfaces::rcl_interfaces__rosidl_typesupport_cpp
  action_msgs::action_msgs__rosidl_typesupport_cpp yaml-cpp nlohmann_json::nlohmann_json)
install(TARGETS driver DESTINATION lib/${PROJECT_NAME})
enable_testing()
add_executable(link-test test/link.cpp)
target_compile_features(link-test PRIVATE cxx_std_17)
target_link_libraries(link-test PRIVATE util)
add_test(NAME link COMMAND link-test)
add_executable(service-events-test test/service_events.cpp)
target_compile_features(service-events-test PRIVATE cxx_std_17)
target_compile_options(service-events-test PRIVATE -Wall -Wextra)
target_link_libraries(service-events-test PRIVATE
  rclcpp::rclcpp rcl::rcl rmw::rmw rcpputils::rcpputils
  rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp)
add_test(NAME service-events COMMAND service-events-test)
ament_package()
