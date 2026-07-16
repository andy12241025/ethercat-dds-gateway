cmake_minimum_required(VERSION 3.16)
project(ethercat_dds_gateway LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra)

# Roadmap toggles (wired up in later milestones):
#   -DWITH_DDS=ON   Fast DDS publish/subscribe layer (M3)
#   -DWITH_SOEM=ON  real EtherCAT axis via SOEM        (M3)
option(WITH_DDS  "Build the Fast DDS bridge" OFF)
option(WITH_SOEM "Build the SOEM EtherCAT axis" OFF)

# Vendor-agnostic core: CiA 402 logic, sim axis, lock-free RT control loop.
add_library(gw_core
  src/sim/sim_axis.cpp
  src/control/control_loop.cpp
)
target_include_directories(gw_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src
)

find_package(Threads REQUIRED)
target_link_libraries(gw_core PUBLIC Threads::Threads)

add_executable(gateway src/app/main.cpp)
target_link_libraries(gateway PRIVATE gw_core)

enable_testing()
add_executable(test_cia402 tests/test_cia402.cpp)
target_link_libraries(test_cia402 PRIVATE gw_core)
add_test(NAME test_cia402 COMMAND test_cia402)
