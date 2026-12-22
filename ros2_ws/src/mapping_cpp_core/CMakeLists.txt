cmake_minimum_required(VERSION 3.10)
project(mapping_cpp_core)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 CONFIG QUIET)
if(NOT pybind11_FOUND)
  find_package(pybind11_vendor REQUIRED)
  find_package(pybind11 CONFIG REQUIRED)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_library(mapping_cpp_core_lib SHARED
  src/fastslam_core.cpp
)

target_include_directories(mapping_cpp_core_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

pybind11_add_module(mapping_cpp_core
  src/pybind_module.cpp
)

target_link_libraries(mapping_cpp_core
  PRIVATE
    mapping_cpp_core_lib
)

install(
  TARGETS
    mapping_cpp_core_lib
  EXPORT export_mapping_cpp_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

set(PYTHON_INSTALL_DIR
    "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages")

install(
  TARGETS mapping_cpp_core
  LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_mapping_cpp_core HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(pybind11)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_fastslam_core test/test_core.cpp)
  target_link_libraries(test_fastslam_core PRIVATE mapping_cpp_core_lib)
  add_test(NAME fastslam_core COMMAND test_fastslam_core)
endif()

ament_package()
