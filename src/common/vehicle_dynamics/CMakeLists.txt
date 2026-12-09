cmake_minimum_required(VERSION 3.8)
project(vehicle_dynamics)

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
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/car.cpp
  src/tyre.cpp
  src/kinematics.cpp
  src/powertrain.cpp
  src/model.cpp
  src/simulator.cpp
  src/analysis.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen yaml-cpp ament_index_cpp::ament_index_cpp)

add_executable(check src/check.cpp)
target_link_libraries(check ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS check DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vehicle_dynamics test/test_vehicle_dynamics.cpp TIMEOUT 120)
  target_link_libraries(test_vehicle_dynamics ${PROJECT_NAME})
  target_compile_definitions(test_vehicle_dynamics PRIVATE
    VEHICLES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../vehicle_config/vehicles")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(ament_index_cpp Eigen3 yaml_cpp_vendor yaml-cpp)
ament_package()
