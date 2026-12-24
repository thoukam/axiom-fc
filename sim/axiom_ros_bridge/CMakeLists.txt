cmake_minimum_required(VERSION 3.8)
project(axiom_ros_bridge)

set(CMAKE_C_STANDARD 99)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(actuator_msgs REQUIRED)

# Compilation du firmware C pur (sans dépendance ROS).
set(FW_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../firmware")
file(GLOB FW_SOURCES "${FW_ROOT}/src/*.c")

add_library(axiom_fw STATIC ${FW_SOURCES})
target_include_directories(axiom_fw PUBLIC "${FW_ROOT}/include")
target_compile_options(axiom_fw PRIVATE -Wall -Wextra)

# Nœud de démonstration historique, sans lien avec le mixer.
find_package(sensor_msgs REQUIRED)
add_executable(axm_bridge_node src/axm_bridge_node.cpp)
target_link_libraries(axm_bridge_node axiom_fw m)
ament_target_dependencies(axm_bridge_node rclcpp sensor_msgs actuator_msgs)

add_executable(axm_mixer_test_node src/axm_mixer_test_node.cpp)
target_link_libraries(axm_mixer_test_node axiom_fw m)
ament_target_dependencies(axm_mixer_test_node rclcpp actuator_msgs)

install(
  TARGETS axm_bridge_node axm_mixer_test_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()