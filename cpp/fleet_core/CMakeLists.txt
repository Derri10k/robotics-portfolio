# C++ planner core for the fleet, with Python bindings (pybind11).
#
#   pip install pybind11
#   cmake -S cpp/fleet_core -B build/fleet_core -DCMAKE_BUILD_TYPE=Release \
#         -Dpybind11_DIR=$(python -m pybind11 --cmakedir) -DPython_EXECUTABLE=$(which python)
#   cmake --build build/fleet_core -j
#   ctest --test-dir build/fleet_core --output-on-failure
#
# The Python module is written straight into src/fleet/, so `from fleet import fleet_core` works.
cmake_minimum_required(VERSION 3.18)
project(fleet_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(fleet_core_lib STATIC src/reservation_table.cpp src/planner.cpp)
target_include_directories(fleet_core_lib PUBLIC include)
set_target_properties(fleet_core_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(fleet_core_lib PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
add_executable(fleet_core_test test/fleet_core_test.cpp)
target_link_libraries(fleet_core_test PRIVATE fleet_core_lib)
target_compile_options(fleet_core_test PRIVATE -UNDEBUG)  # keep assert() active in Release
add_test(NAME fleet_core_test COMMAND fleet_core_test)

find_package(Python COMPONENTS Interpreter Development.Module REQUIRED)
find_package(pybind11 CONFIG REQUIRED)
pybind11_add_module(fleet_core src/bindings.cpp)
target_link_libraries(fleet_core PRIVATE fleet_core_lib)
set_target_properties(fleet_core PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../../src/fleet)
