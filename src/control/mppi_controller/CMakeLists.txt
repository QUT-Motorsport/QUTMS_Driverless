cmake_minimum_required(VERSION 3.8)
project(mppi_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(vehicle_dynamics REQUIRED)

add_library(mppi_core SHARED src/path.cpp src/corridor.cpp src/mppi.cpp src/closed_loop.cpp)
target_include_directories(mppi_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(mppi_core PUBLIC vehicle_dynamics::vehicle_dynamics Threads::Threads)

install(TARGETS mppi_core EXPORT export_mppi_core LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

ament_export_targets(export_mppi_core HAS_LIBRARY_TARGET)
ament_export_dependencies(vehicle_dynamics)
ament_package()
