cmake_minimum_required(VERSION 3.8)
project(ponderada)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cg_interfaces REQUIRED)

include_directories(include)

add_executable(desafio1 src/desafio1.cpp src/path_planning.cpp)
ament_target_dependencies(desafio1 rclcpp cg_interfaces)

add_executable(desafio2 src/desafio2.cpp src/path_planning.cpp)
ament_target_dependencies(desafio2 rclcpp cg_interfaces)


install(TARGETS
  desafio1
  desafio2
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
